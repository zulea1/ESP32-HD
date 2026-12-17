/**
 * ============================================================================
 * File      : src/common/elm_server.cpp
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2)
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * Version   : see FIRMWARE_VERSION_STR / FIRMWARE_BUILD_NUM_STR in src/common/config.h
 * ============================================================================
 * ELM327 TCP server - see elm_server.h for the behaviour. This file is only the glue:
 * socket handling + binding ElmEngine (elm_engine.cpp) to the firmware's existing transport.
 * ============================================================================
 */
#include "elm_server.h"
#include "elm_engine.h"
#include "can_adapters.h"
#include "config.h"
#include "uds_handler.h"
#include "can_driver.h"
#include "vpw_handler.h"
#include "web_server.h"
#include "ecm_flash.h"
#include "proc_runner.h"
#include "vpw_proc.h"
#include "vpw_hwtest.h"

#include <WiFi.h>
#include <lwip/sockets.h>
#include <errno.h>

static int       s_listen       = -1;
static int       s_client       = -1;
static uint32_t  s_connectedMs  = 0;
static uint32_t  s_lastRxMs     = 0;
static uint32_t  s_rejected     = 0;
static uint32_t  s_sessions     = 0;
static bool      s_disconnectReq = false;
static char      s_peer[16]     = {0};
static char      s_lastEnd[40]  = {0};    // why the last session ended (status page)
static ElmEngine s_engine;
static GvretEngine s_gvret;
static SlcanEngine s_slcan;
static uint8_t   s_proto        = ADAPTER_ELM327;   // protocol of the open listening socket
static uint32_t  s_framesRx     = 0;      // GVRET / SLCAN: frames forwarded to the client (this session)
static uint32_t  s_framesFiltered = 0;    // ... and frames the 0x7DF..0x7FF filter held back
static uint32_t  s_dropsBase    = 0;      // UdsHandler::rawCaptureDrops() at connect
static char      s_tx[384];
static size_t    s_txLen        = 0;

// ---------------------------------------------------------------------------------------------
// Socket output (engine -> client). Buffered; flushed when full and after each received chunk.
// ---------------------------------------------------------------------------------------------
static void flushTx() {
    if (s_client < 0) { s_txLen = 0; return; }
    size_t off = 0;
    const uint32_t t0 = millis();
    while (off < s_txLen) {
        int w = lwip_send(s_client, s_tx + off, s_txLen - off, 0);
        if (w > 0) { off += (size_t)w; continue; }
        if (w < 0 && (errno == EAGAIN || errno == EWOULDBLOCK) && millis() - t0 < 1500) { delay(2); continue; }
        break;   // peer gone or stuck: the next recv() reports it
    }
    s_txLen = 0;
}

static void engineWrite(const char *s, size_t n, void *) {
    while (n > 0) {
        size_t room = sizeof(s_tx) - s_txLen;
        if (room == 0) { flushTx(); room = sizeof(s_tx); }
        size_t k = n < room ? n : room;
        memcpy(s_tx + s_txLen, s, k);
        s_txLen += k; s += k; n -= k;
    }
}

// ---------------------------------------------------------------------------------------------
// CAN ID filter (settings.adapter_uds_filter, all three protocols, both directions): only the UDS
// diagnostic IDs 0x7DF..0x7FF (11-bit) pass.
// ---------------------------------------------------------------------------------------------
static bool idAllowed(uint32_t id, bool ext) {
    return !settings.adapter_uds_filter || (!ext && id >= ADAPTER_UDS_ID_LO && id <= ADAPTER_UDS_ID_HI);
}

// ---------------------------------------------------------------------------------------------
// Bus bindings
// ---------------------------------------------------------------------------------------------
static int busCan(void *, uint16_t txId, const uint8_t *req, uint8_t reqLen, uint32_t timeoutMs,
                  uint8_t *resp, uint16_t respMax, uint16_t *respLen, uint16_t *rxId) {
    *respLen = 0; *rxId = 0;
    if (settings.can_bitrate != 500000U) return -2;            // protocol 6 is CAN 500 kbps only
    if (!idAllowed(txId, false)) return -2;                     // outside 0x7DF..0x7FF with the filter on
    // Same recursive lock as every UDS function (and as the ECM map restore, which holds it for
    // the whole restore): if it is not free soon, answer BUS BUSY instead of queueing behind it.
    if (!UdsHandler::lockBus(ELM_BUS_LOCK_WAIT_MS)) return -1;
    static UdsRawResult res;                                    // 104 B, kept off the loop stack
    if (timeoutMs < 100) timeoutMs = 100;
    bool ok = UdsHandler::rawTransaction(txId, req, reqLen, res, timeoutMs);
    UdsHandler::unlockBus();
    if (!res.tx_ok) return -2;
    if (!ok || !res.got_reply) return 0;
    uint16_t n = res.len < respMax ? res.len : respMax;
    memcpy(resp, res.data, n);
    *respLen = n;
    *rxId = res.rx_id;
    return 1;
}

static int busVpw(void *, const uint8_t *frame, uint8_t frameLen, uint32_t timeoutMs,
                  bool (*sink)(const uint8_t *, uint8_t, void *), void *sinkCtx) {
    if (timeoutMs < 100) timeoutMs = 100;
    return VpwHandler::rawFramesVpw(frame, frameLen, ELM_BUS_LOCK_WAIT_MS, timeoutMs, sink, sinkCtx);
}

// ---- Raw CAN mode (ATCAF0) ------------------------------------------------------------------
// While the client is in raw mode every standard frame 0x700..0x7FF is diverted from the UDS
// reassembler into s_rawQ (the same capture hook the ECM flash engine uses), so the UDS handler adds
// no ISO-TP handling, automatic Flow Control or TesterPresent of its own: the client owns the
// conversation, exactly as with a real ELM327 in ATCAF0. The queue is created on first use and
// kept (about 1.5 KB of heap); it is never deleted because the CAN task may be posting to it.
static QueueHandle_t s_rawQ  = nullptr;
static bool          s_rawOn = false;
static const UBaseType_t ELM_RAW_QUEUE_FRAMES = 64;

// ELM327 behaviour: any character received while the adapter is listening to the bus stops the
// listening at once, and that character is thrown away. Returns 1 = interrupted, 2 = client gone.
static int pollInterrupt() {
    if (s_client < 0) return 2;
    uint8_t b;
    const int n = lwip_recv(s_client, &b, 1, MSG_DONTWAIT);
    if (n == 1) { s_lastRxMs = millis(); return 1; }
    if (n == 0) return 2;                                        // closed: service() reports it on its next recv()
    return (errno == EAGAIN || errno == EWOULDBLOCK) ? 0 : 2;
}

static bool ensureRawQueue() {
    if (!s_rawQ) s_rawQ = xQueueCreate(ELM_RAW_QUEUE_FRAMES, sizeof(twai_message_t));
    return s_rawQ != nullptr;
}

static void busCanRawMode(void *, bool on) {
    if (on) {
        if (!ensureRawQueue()) return;
        xQueueReset(s_rawQ);
        UdsHandler::rawCaptureBegin(s_rawQ, 0x700, 0x700);
        s_rawOn = true;
    } else if (s_rawOn) {
        UdsHandler::rawCaptureEnd();
        s_rawOn = false;
    }
}

static int busCanRaw(void *, const ElmRawReq &q,
                     uint32_t (*sink)(uint16_t, const uint8_t *, uint8_t, void *), void *sinkCtx, bool *interrupted) {
    *interrupted = false;
    if (settings.can_bitrate != 500000U || !s_rawOn || !s_rawQ) return -2;
    if (!UdsHandler::lockBus(ELM_BUS_LOCK_WAIT_MS)) return -1;   // same lock as every UDS function
    twai_message_t m;
    while (xQueueReceive(s_rawQ, &m, 0) == pdTRUE) {}            // drop frames that arrived while not listening
    if (!idAllowed(q.txId, false) || !CanDriver::transmit(q.txId, false, false, q.len, q.data)) { UdsHandler::unlockBus(); return -2; }
    int count = 0;
    if (!q.wait) {
        if (q.postDelayMs) delay(q.postDelayMs);                  // STmin asked by the receiver of a multi-frame request
    } else {
        uint32_t window = q.timeoutMs < 4 ? 4 : q.timeoutMs;     // first frame: ATST; then whatever sink() asks for
        const uint32_t start = millis();
        uint32_t windowStart = start;
        for (;;) {
            const uint32_t now = millis();
            if (now - windowStart >= window || now - start >= 60000) break;
            if (pollInterrupt()) { *interrupted = true; break; }
            uint32_t left = window - (now - windowStart);
            if (left > 4) left = 4;                              // short slices: an interrupt character is seen within a few ms
            if (xQueueReceive(s_rawQ, &m, pdMS_TO_TICKS(left) ? pdMS_TO_TICKS(left) : 1) != pdTRUE) continue;
            if (m.extd || m.rtr || ((m.identifier ^ q.filtId) & q.filtMask) != 0 || !idAllowed(m.identifier, false)) continue;
            const uint8_t dlc = m.data_length_code > 8 ? 8 : m.data_length_code;
            if (q.autoFc && dlc >= 2 && (m.data[0] & 0xF0) == 0x10) {
                const uint32_t fcId = q.fcId ? q.fcId : (q.txId == 0x7DF ? (m.identifier - 8) : q.txId);
                CanDriver::transmit(fcId, false, false, 8, q.fcData);
            }
            window = sink((uint16_t)m.identifier, m.data, dlc, sinkCtx);
            flushTx();                                           // each frame goes out on TCP as it arrives
            count++;
            windowStart = millis();
            if (window == 0 || (q.maxFrames && count >= q.maxFrames)) break;
        }
    }
    UdsHandler::unlockBus();
    return count;
}

// ATMA: listen only, until the client sends a character or disconnects (5 min safety cap).
static int busCanMonitor(void *, uint16_t filtId, uint16_t filtMask,
                         uint32_t (*sink)(uint16_t, const uint8_t *, uint8_t, void *), void *sinkCtx) {
    if (settings.can_bitrate != 500000U || !ensureRawQueue()) return -2;
    if (!UdsHandler::lockBus(ELM_BUS_LOCK_WAIT_MS)) return -1;
    flushTx();
    xQueueReset(s_rawQ);                                         // frames from before the command are not shown
    UdsHandler::rawCaptureBegin(s_rawQ, filtId, filtMask);
    int count = 0;
    const uint32_t start = millis();
    twai_message_t m;
    while (millis() - start < 300000UL && !pollInterrupt()) {
        if (xQueueReceive(s_rawQ, &m, 4) != pdTRUE) continue;
        if (m.extd || m.rtr || !idAllowed(m.identifier, false)) continue;
        sink((uint16_t)m.identifier, m.data, m.data_length_code > 8 ? 8 : m.data_length_code, sinkCtx);
        flushTx();
        count++;
    }
    if (s_rawOn) UdsHandler::rawCaptureBegin(s_rawQ, 0x700, 0x700);   // back to the raw-mode capture range
    else         UdsHandler::rawCaptureEnd();
    UdsHandler::unlockBus();
    return count;
}

// ---- GVRET / SLCAN: plain CAN bridges ---------------------------------------------------------
// While a client is connected every received frame is diverted into s_rawQ (the same capture hook
// and queue as ELM raw mode) and streamed to the client from service(); the UDS handler sees
// nothing, so it adds no traffic of its own. A frame the client sends takes the UDS bus lock for
// the transmit, like every other diagnostic function.
static void adapterWrite(const char *s, size_t n, void *) {
    if (s_txLen + n > sizeof(s_tx)) flushTx();
    if (n > sizeof(s_tx)) return;
    memcpy(s_tx + s_txLen, s, n);
    s_txLen += n;
}

static bool adapterTx(void *, uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t len) {
    if (!idAllowed(id, ext)) return false;
    if (!UdsHandler::lockBus(ELM_BUS_LOCK_WAIT_MS)) return false;
    const bool ok = CanDriver::transmit(id, ext, rtr, len, data);
    UdsHandler::unlockBus();
    return ok;
}

static uint32_t adapterMicros(void *) { return (uint32_t)micros(); }
static uint32_t adapterBitrate(void *) { return settings.can_bitrate; }

static void streamBegin() {
    if (!ensureRawQueue()) return;
    xQueueReset(s_rawQ);
    s_framesRx = 0; s_framesFiltered = 0;
    s_dropsBase = UdsHandler::rawCaptureDrops();
    // Filter on: the hook only has to take 0x700..0x7FF (the exact 0x7DF..0x7FF check is done when
    // the frame is taken from the queue). Filter off: every frame, extended and remote included.
    if (settings.adapter_uds_filter) UdsHandler::rawCaptureBegin(s_rawQ, 0x700, 0x700);
    else                             UdsHandler::rawCaptureBegin(s_rawQ, 0, 0, true);
    s_rawOn = true;
}

// Frames -> client. At most one queue-full per call, so the web status page keeps answering.
static void streamPump() {
    if (!s_rawOn || !s_rawQ) return;
    twai_message_t m;
    for (UBaseType_t i = 0; i < ELM_RAW_QUEUE_FRAMES && xQueueReceive(s_rawQ, &m, 0) == pdTRUE; i++) {
        if (!idAllowed(m.identifier, m.extd)) { s_framesFiltered++; continue; }
        const uint8_t dlc = m.data_length_code > 8 ? 8 : m.data_length_code;
        const bool sent = (s_proto == ADAPTER_GVRET) ? s_gvret.onFrame(m.identifier, m.extd, m.rtr, m.data, dlc)
                                                     : s_slcan.onFrame(m.identifier, m.extd, m.rtr, m.data, dlc);
        if (sent) s_framesRx++;
    }
    flushTx();
}

// GVRET discovery: ESP32RET announces itself with a 4-byte UDP broadcast to port 17222 once a
// second and SavvyCAN lists every sender as a remote GVRET device. Sent only in GVRET mode.
static int      s_udp = -1;
static uint32_t s_udpLastMs = 0;
static void gvretAnnounce() {
    if (millis() - s_udpLastMs < 1000) return;
    s_udpLastMs = millis();
    if (s_udp < 0) {
        s_udp = lwip_socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (s_udp < 0) return;
        int one = 1;
        lwip_setsockopt(s_udp, SOL_SOCKET, SO_BROADCAST, &one, sizeof(one));
        lwip_fcntl(s_udp, F_SETFL, lwip_fcntl(s_udp, F_GETFL, 0) | O_NONBLOCK);
    }
    static const uint8_t ping[4] = { 0x1C, 0xEF, 0xAC, 0xED };
    struct sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(GVRET_UDP_PORT);
    a.sin_addr.s_addr = (uint32_t)(settings.wifi_ap_mode ? WiFi.softAPBroadcastIP() : WiFi.broadcastIP());
    lwip_sendto(s_udp, ping, sizeof(ping), 0, (struct sockaddr *)&a, sizeof(a));
}

// ATRV: the board has no battery-voltage input, so the value is the ECM's own battery voltage
// (DID 0x0200, the same read the output-test battery safeguard uses). A fresh read is only done when
// the engine allows bus use (formatted CAN mode) and at most every 2 s; otherwise the last value read
// since boot is returned.
static bool busVoltage(void *, bool mayUseBus, float *volts) {
    static float    lastV = 0;
    static bool     have = false;
    static uint32_t lastMs = 0;
    if (mayUseBus && settings.can_bitrate == 500000U && (!have || millis() - lastMs >= 2000)) {
        float v = 0;
        if (UdsHandler::lockBus(ELM_BUS_LOCK_WAIT_MS)) {
            if (MainWebServer::readEcmBatteryVoltage(v) && v > 0.0f) { lastV = v; have = true; lastMs = millis(); }
            UdsHandler::unlockBus();
        }
    }
    if (!have) return false;
    *volts = lastV;
    return true;
}

static uint8_t busPreferred(void *) { return settings.active_bus == BUS_VPW ? 2 : 6; }

// Long-running operations that own a bus for a long time: switching to ELM327 mode (and, as a
// second line of defence, a new ELM client) is refused while one of them runs.
const char *ElmServer::busyReason() {
    if (EcmFlash::isRunning())            return "ECM map backup/restore running";
    if (ProcRunner::isActive())           return "guided procedure running";
    if (VpwProc::isActive())              return "VPW guided procedure running";
    if (VpwHwTest::isTxLoopRunning())     return "VPW bench TX loop running";
    return nullptr;
}

// ---------------------------------------------------------------------------------------------
static void closeClient(const char *why) {
    if (s_client < 0) return;
    flushTx();
    lwip_close(s_client);
    s_client = -1;
    busCanRawMode(nullptr, false);         // leave raw CAN mode: 0x7xx frames go back to the UDS handler
    snprintf(s_lastEnd, sizeof(s_lastEnd), "%s", why);
    Serial.printf("[ELM] %s client %s disconnected (%s) after %u s\n", ElmServer::protoName(), s_peer, why,
                  (unsigned)((millis() - s_connectedMs) / 1000));
}

const char *ElmServer::protoName() {
    const uint8_t p = s_listen >= 0 ? s_proto : settings.adapter_proto;
    return p == ADAPTER_GVRET ? "GVRET" : p == ADAPTER_SLCAN ? "SLCAN" : "ELM327";
}

uint16_t ElmServer::port() {
    const uint8_t p = s_listen >= 0 ? s_proto : settings.adapter_proto;
    return p == ADAPTER_GVRET ? GVRET_TCP_PORT : p == ADAPTER_SLCAN ? SLCAN_TCP_PORT : ELM_TCP_PORT;
}

static void openListen() {
    if (s_listen >= 0) return;
    s_proto = settings.adapter_proto;
    s_listen = lwip_socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
    if (s_listen < 0) { Serial.println("[ELM] socket() failed"); return; }
    int one = 1;
    lwip_setsockopt(s_listen, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(ElmServer::port());
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (lwip_bind(s_listen, (struct sockaddr *)&a, sizeof(a)) != 0 || lwip_listen(s_listen, 1) != 0) {
        Serial.printf("[ELM] bind/listen on port %u failed (errno %d)\n", (unsigned)ElmServer::port(), errno);
        lwip_close(s_listen); s_listen = -1; return;
    }
    lwip_fcntl(s_listen, F_SETFL, lwip_fcntl(s_listen, F_GETFL, 0) | O_NONBLOCK);
    Serial.printf("[ELM] %s TCP server listening on port %u (one client)\n", ElmServer::protoName(), (unsigned)ElmServer::port());
}

static void closeListen() {
    if (s_listen < 0) return;
    lwip_close(s_listen);
    s_listen = -1;
    if (s_udp >= 0) { lwip_close(s_udp); s_udp = -1; }
    Serial.println("[ELM] adapter TCP server stopped");
}

void ElmServer::begin() {
    static const ElmBus bus = { busCan, busVpw, busCanRawMode, busCanRaw, busCanMonitor, busVoltage, busPreferred, nullptr };
    s_engine.begin(bus, engineWrite, nullptr);
    static const CanAdapterBus abus = { adapterWrite, adapterTx, adapterMicros, adapterBitrate, nullptr };
    s_gvret.begin(abus);
    s_slcan.begin(abus);
    if (settings.elm_enabled) openListen();
    else Serial.println("[ELM] adapter TCP server off (web UI mode)");
}

void ElmServer::setEnabled(bool enabled) {
    if (enabled && s_listen >= 0 && s_proto == settings.adapter_proto) return;   // already serving this protocol
    closeClient(enabled ? "adapter protocol changed" : "switched back to the web UI");
    closeListen();
    if (enabled) openListen();
}

// The 0x7DF..0x7FF filter was switched: a connected GVRET / SLCAN client keeps its session, only
// the capture range changes. (ELM327 reads the setting on every request.)
void ElmServer::filterChanged() {
    if (s_client >= 0 && s_proto != ADAPTER_ELM327) streamBegin();
}

void ElmServer::service() {
    if (s_listen < 0) return;
    const uint32_t now = millis();
    if (s_proto == ADAPTER_GVRET) gvretAnnounce();

    // 1. Pending connections: take the first one, refuse every other.
    for (;;) {
        struct sockaddr_in pa = {};
        socklen_t pl = sizeof(pa);
        int c = lwip_accept(s_listen, (struct sockaddr *)&pa, &pl);
        if (c < 0) break;
        char ip[16];
        inet_ntoa_r(pa.sin_addr, ip, sizeof(ip));
        if (s_client >= 0) {
            s_rejected++;
            Serial.printf("[ELM] refused second client %s (only one connection allowed, %s connected)\n", ip, s_peer);
            lwip_close(c);
            continue;
        }
        const char *busy = busyReason();
        if (busy) {
            s_rejected++;
            Serial.printf("[ELM] refused client %s: %s\n", ip, busy);
            static const char msg[] = "DEVICE BUSY\r\r>";
            if (s_proto == ADAPTER_ELM327) lwip_send(c, msg, sizeof(msg) - 1, 0);
            lwip_close(c);
            continue;
        }
        int one = 1, idle = 10, intvl = 5, cnt = 3;
        lwip_setsockopt(c, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof(one));
        lwip_setsockopt(c, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof(idle));
        lwip_setsockopt(c, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
        lwip_setsockopt(c, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof(cnt));
        lwip_setsockopt(c, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
        lwip_fcntl(c, F_SETFL, lwip_fcntl(c, F_GETFL, 0) | O_NONBLOCK);
        s_client = c;
        memcpy(s_peer, ip, sizeof(s_peer));
        s_connectedMs = s_lastRxMs = millis();
        s_disconnectReq = false;
        s_sessions++;
        s_engine.reset();
        s_gvret.reset();
        s_slcan.reset();
        s_txLen = 0;
        if (s_proto != ADAPTER_ELM327) streamBegin();
        Serial.printf("[ELM] %s client %s connected\n", ElmServer::protoName(), s_peer);
    }

    if (s_client < 0) return;

    // 2. Disconnect requested from the web status page.
    if (s_disconnectReq) { s_disconnectReq = false; closeClient("disconnected from web UI"); return; }

    // 3. Incoming bytes -> engine (bus requests run synchronously in here).
    uint8_t buf[64];
    for (uint8_t rounds = 0; rounds < 4; rounds++) {
        int n = lwip_recv(s_client, buf, sizeof(buf), 0);
        if (n > 0) {
            s_lastRxMs = millis();
            if (s_proto == ADAPTER_GVRET)      s_gvret.feed(buf, (size_t)n);
            else if (s_proto == ADAPTER_SLCAN) s_slcan.feed(buf, (size_t)n);
            else                               s_engine.feed(buf, (size_t)n);
            flushTx();
            continue;
        }
        if (n == 0) { closeClient("closed by client"); return; }
        if (errno == EAGAIN || errno == EWOULDBLOCK) break;
        closeClient(errno == ETIMEDOUT ? "keepalive timeout" : "connection error");
        return;
    }

    // 4. GVRET / SLCAN: received frames -> client.
    if (s_proto != ADAPTER_ELM327) { streamPump(); return; }

    // 5. Inactivity timeout (ELM327 only: a GVRET / SLCAN client may just listen; TCP keepalive
    //    still drops a dead one).
    if (millis() - s_lastRxMs >= ELM_IDLE_TIMEOUT_MS) closeClient("idle timeout");
    (void)now;
}

bool ElmServer::isActive() { return s_client >= 0; }

void ElmServer::requestDisconnect() { if (s_client >= 0) s_disconnectReq = true; }

// Copies `src` for embedding in a JSON string: the client controls these bytes, so quotes and
// backslashes are replaced (the engine already dropped control characters).
static void jsonSafe(char *dst, size_t n, const char *src) {
    size_t i = 0;
    for (; src[i] && i + 1 < n; i++) dst[i] = (src[i] == '"' || src[i] == '\\' || (uint8_t)src[i] < 0x20) ? '?' : src[i];
    dst[i] = '\0';
}

void ElmServer::statusJson(char *buf, size_t len) {
    char proto[40], lastCmd[72], lastResp[40], hdr[12];
    s_engine.protocolName(proto, sizeof(proto));
    ElmEngine::Info inf;
    s_engine.info(inf);
    jsonSafe(lastCmd, sizeof(lastCmd), inf.lastCmd);
    jsonSafe(lastResp, sizeof(lastResp), inf.lastResp);
    if (inf.headerSet) snprintf(hdr, sizeof(hdr), "%02X %02X %02X", inf.header[0], inf.header[1], inf.header[2]);
    else               snprintf(hdr, sizeof(hdr), "default");
    const uint32_t now = millis();
    const bool active = s_client >= 0;
    const bool stream = active && s_proto != ADAPTER_ELM327;
    const bool gv = s_proto == ADAPTER_GVRET;
    int k = snprintf(buf, len,
             "{\"proto\":\"%s\",\"filter\":%s,\"can_bitrate\":%u,\"frames_rx\":%u,\"frames_tx\":%u,\"tx_refused\":%u,"
             "\"filtered\":%u,\"dropped\":%u,\"channel_open\":%s,\"listen_only\":%s,",
             protoName(), settings.adapter_uds_filter ? "true" : "false", (unsigned)settings.can_bitrate,
             stream ? (unsigned)s_framesRx : 0U,
             stream ? (unsigned)(gv ? s_gvret.txFrames() : s_slcan.txFrames()) : 0U,
             stream ? (unsigned)(gv ? s_gvret.txRefused() : s_slcan.txRefused()) : 0U,
             stream ? (unsigned)s_framesFiltered : 0U,
             stream ? (unsigned)(UdsHandler::rawCaptureDrops() - s_dropsBase) : 0U,
             (stream && (gv || s_slcan.isOpen())) ? "true" : "false",
             (stream && (gv ? s_gvret.listenOnly() : s_slcan.listenOnly())) ? "true" : "false");
    if (k < 0 || (size_t)k >= len) { if (len) buf[0] = '\0'; return; }
    buf += k; len -= (size_t)k;
    snprintf(buf, len,
             "\"ok\":true,\"enabled\":%s,\"listening\":%s,\"active\":%s,\"ip\":\"%s\",\"port\":%u,\"peer\":\"%s\",\"connected_s\":%u,"
             "\"idle_s\":%u,\"idle_timeout_s\":%u,\"protocol\":\"%s\",\"requests\":%u,\"sessions\":%u,"
             "\"rejected\":%u,\"last_end\":\"%s\",\"last_cmd\":\"%s\",\"last_resp\":\"%s\",\"no_data\":%u,\"bus_busy\":%u,"
             "\"errors\":%u,\"header\":\"%s\",\"timeout_ms\":%u,\"echo\":%s,\"headers\":%s,\"spaces\":%s,\"linefeeds\":%s,\"raw_can\":%s}",
             settings.elm_enabled ? "true" : "false", s_listen >= 0 ? "true" : "false", active ? "true" : "false",
             (settings.wifi_ap_mode ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str(), (unsigned)port(),
             active ? s_peer : "", active ? (unsigned)((now - s_connectedMs) / 1000) : 0U,
             active ? (unsigned)((now - s_lastRxMs) / 1000) : 0U, (unsigned)(ELM_IDLE_TIMEOUT_MS / 1000),
             active ? proto : "", (unsigned)s_engine.requests(), (unsigned)s_sessions,
             (unsigned)s_rejected, s_lastEnd, lastCmd, lastResp, (unsigned)inf.noData, (unsigned)inf.busBusy,
             (unsigned)inf.errors, hdr, (unsigned)inf.timeoutMs, inf.echo ? "true" : "false",
             inf.headers ? "true" : "false", inf.spaces ? "true" : "false", inf.linefeeds ? "true" : "false",
             inf.rawCan ? "true" : "false");
}
