/**
 * vpw_phy.cpp : J1850-VPW software PHY on the ESP32 RMT peripheral.
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * Ported from the ESP32-HD-EMU bike simulator's VPW responder PHY (generic TX/RX, direction-agnostic).
 * Independent of the CAN side (src/can/driver/can_driver.*) - no shared code, no shared pins.
 */
#include "vpw_phy.h"
#include "config.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_rx.h"
#include "driver/rmt_encoder.h"
#include "driver/gpio.h"
#include "soc/gpio_struct.h"
#include "freertos/queue.h"
#include "driver/mcpwm_cap.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "vpw_longframe.h"

static bool s_invert = false;   // invert both VPW pins (hardcoded true in begin() - see comment there)

// --- VPW symbol timing (microseconds = RMT ticks at 1 MHz) ------------------
#define VPW_TICK_HZ        1000000UL
#define VPW_SOF_US         200     // start of frame (active)
#define VPW_SHORT_US       64      // nominal short pulse
#define VPW_LONG_US        128     // nominal long pulse
#define VPW_EOF_US         280     // end of frame (passive) - emitted as idle-low after TX
// decode thresholds (us)
#define VPW_SHORTLONG_TH   96      // < = short, > = long
#define VPW_SOF_MIN        163     // active pulse this long or more = SOF
#define VPW_EOD_MIN        200     // passive this long or more = end of data/frame
// RX glitch filter. The RMT HW filter counter runs off the 80 MHz source clock
// (8-bit), so signal_range_min_ns must be < 255/80MHz = 3187 ns - NOT the 1 us
// channel tick. 2000 ns is safely below that and far under a 64 us VPW pulse.
#define VPW_GLITCH_NS      2000
#define VPW_IDLE_NS        300000  // RX stop/idle threshold (300 us >= EOF)

#define VPW_MAX_BYTES      16
#define VPW_MAX_PULSES     (1 + VPW_MAX_BYTES * 8 + 2)
#define VPW_MAX_SYMS       (VPW_MAX_PULSES / 2 + 2)
#define VPW_RX_SYMS        256

static rmt_channel_handle_t s_tx = nullptr;
static rmt_channel_handle_t s_rx = nullptr;
static rmt_encoder_handle_t s_copy = nullptr;
static QueueHandle_t        s_rxQ = nullptr;        // carries num_symbols of a completed receive
static rmt_symbol_word_t    s_rxbuf[VPW_RX_SYMS];
static volatile bool        s_ready = false;
static bool                 s_armed = false;        // a receive is in progress (armed, not yet completed)

static uint32_t s_txFrames = 0, s_rxFrames = 0, s_rxCrcErr = 0;
static uint8_t  s_rxPin = 0xFF;

// ---- long frames (see vpw_phy.h): RMT simple encoder for TX, MCPWM edge capture for RX ----------------------
#define VPW_LONG_MAX_TX     1024           // message bytes (without CRC) accepted by sendLong()
#define VPW_LONG_RX_BYTES   320            // biggest long frame we decode (map block = 268 + CRC)
#define VPW_RING_N          4096           // captured edges (power of 2); a 268-byte frame is ~2150 edges
struct VpwTxJob { const uint8_t* msg; uint16_t n; uint8_t crc; uint32_t pulses; };
static VpwTxJob              s_txJob;
static rmt_encoder_handle_t  s_simple = nullptr;
static volatile bool         s_txBusy = false;     // our own frame is on the wire: the capture ignores its echo
static mcpwm_cap_timer_handle_t   s_capTimer = nullptr;
static mcpwm_cap_channel_handle_t s_capChan  = nullptr;
static uint32_t*             s_ring = nullptr;
static volatile uint32_t     s_head = 0, s_tail = 0;
static volatile uint32_t     s_lastEdgeUs = 0;
static volatile uint32_t     s_ringOvf = 0;
static uint32_t              s_capTpu = 80;        // capture ticks per microsecond
static VpwEdgeDecoder        s_dec;
static uint8_t               s_decBuf[VPW_LONG_RX_BYTES];

uint32_t VpwPhy::txFrames()    { return s_txFrames; }
uint32_t VpwPhy::rxFrames()    { return s_rxFrames; }
uint32_t VpwPhy::rxCrcErrors() { return s_rxCrcErr; }
bool     VpwPhy::isReady()     { return s_ready; }

// --- SAE J1850 CRC-8 (poly 0x1D) --------------------------------------------
uint8_t VpwPhy::crc8(const uint8_t* d, uint8_t n) {
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
    }
    return (uint8_t)(crc ^ 0xFF);
}

// RX-done ISR callback: hand the symbol count to the waiting task.
static bool IRAM_ATTR rxDoneCb(rmt_channel_handle_t ch, const rmt_rx_done_event_data_t* ev, void* ctx) {
    (void)ch; (void)ctx;
    BaseType_t hp = pdFALSE;
    uint32_t n = ev->num_symbols;
    if (s_rxQ) xQueueSendFromISR(s_rxQ, &n, &hp);
    return hp == pdTRUE;
}

// RMT simple-encoder callback: emits the symbols of s_txJob on demand (2 pulses per symbol), so a frame of any
// length needs no symbol buffer. Runs from the RMT ISR while the frame is being sent (ping-pong refill).
static size_t vpwSimpleEnc(const void* data, size_t dataSize, size_t written, size_t freeSyms,
                           rmt_symbol_word_t* syms, bool* done, void* arg) {
    (void)dataSize; (void)arg;
    const VpwTxJob* j = (const VpwTxJob*)data;
    const uint32_t total = (j->pulses + 1) / 2;
    size_t k = 0;
    while (written + k < total && k < freeSyms) {
        uint32_t p = (uint32_t)(written + k) * 2;
        uint8_t a; uint16_t us;
        rmt_symbol_word_t s = {};
        vpwPulseAt(j->msg, j->n, j->crc, p, a, us);
        s.level0 = a; s.duration0 = us;
        if (p + 1 < j->pulses) { vpwPulseAt(j->msg, j->n, j->crc, p + 1, a, us); s.level1 = a; s.duration1 = us; }
        else                   { s.level1 = 0; s.duration1 = VPWL_EOF_TX_US; }     // logical passive (pad HIGH)
        syms[k++] = s;
    }
    if (written + k >= total) *done = true;
    return k;
}

static bool IRAM_ATTR txDoneCb(rmt_channel_handle_t ch, const rmt_tx_done_event_data_t* ev, void* ctx) {
    (void)ch; (void)ev; (void)ctx;
    s_txBusy = false;
    return false;
}

bool VpwPhy::begin(uint8_t txPin, uint8_t rxPin) {
    end();
    s_rxQ = xQueueCreate(4, sizeof(uint32_t));
    if (!s_rxQ) return false;

    // The Harley VPW hardware interface is inverting in BOTH directions (confirmed on the
    // bench: RX decodes correctly and TX is accepted only with invert on), so this is
    // hardcoded rather than a user setting.
    s_invert = true;                  // inverting transceiver: flip TX idle/levels and RX decode

    rmt_tx_channel_config_t txc = {};
    txc.gpio_num          = (gpio_num_t)txPin;
    txc.clk_src           = RMT_CLK_SRC_DEFAULT;
    txc.resolution_hz     = VPW_TICK_HZ;
    txc.mem_block_symbols = 64;
    txc.trans_queue_depth = 4;
    // Both directions inverted. TX uses HARDWARE inversion (invert_out): the RMT inverts the
    // data symbols AND the idle level at the pad. We build the normal/logical VPW waveform and
    // the peripheral flips it, so active -> pad LOW, passive -> pad HIGH. init_level/eot_level
    // are the LOGICAL idle (0 = passive); invert_out flips them so the pad idles HIGH. This only
    // works now that the pad is forced push-pull (open-drain bit cleared below) - otherwise the
    // idle HIGH is merely released/weak instead of actively driven.
    txc.flags.invert_out  = s_invert ? 1 : 0;   // HW inversion of data + idle
    txc.flags.io_od_mode  = 0;                   // push-pull, never open-drain
    txc.flags.init_level  = 0;                   // logical idle = passive; inverted -> pad HIGH
    if (rmt_new_tx_channel(&txc, &s_tx) != ESP_OK) { end(); return false; }
    // Force true push-pull on the TX pad. The pad's open-drain bit (pad_driver) can be left set
    // by a previous firmware mode (the earlier open-drain build) and neither a reflash nor the
    // RMT re-config reliably clears it, which leaves HIGH bits released (hi-Z, weakly pulled)
    // instead of actively driven - exactly the open-drain-while-transmitting you measured
    // (HIGH collapses under a 1k load). Clear the bit directly; this touches only the drive
    // type, not the RMT GPIO-matrix routing, so transmission is unaffected.
    GPIO.pin[txPin].pad_driver = 0;                              // 0 = push-pull, 1 = open-drain
    gpio_set_pull_mode((gpio_num_t)txPin, GPIO_FLOATING);        // no pull resistors on TX

    rmt_copy_encoder_config_t cc = {};
    if (rmt_new_copy_encoder(&cc, &s_copy) != ESP_OK) { end(); return false; }
    rmt_simple_encoder_config_t sc = {};
    sc.callback = vpwSimpleEnc;
    sc.arg = nullptr;
    sc.min_chunk_size = 1;
    if (rmt_new_simple_encoder(&sc, &s_simple) != ESP_OK) { end(); return false; }
    rmt_tx_event_callbacks_t tcb = {};
    tcb.on_trans_done = txDoneCb;
    rmt_tx_register_event_callbacks(s_tx, &tcb, nullptr);
    s_rxPin = rxPin;

    rmt_rx_channel_config_t rxc = {};
    rxc.gpio_num          = (gpio_num_t)rxPin;
    rxc.clk_src           = RMT_CLK_SRC_DEFAULT;
    rxc.resolution_hz     = VPW_TICK_HZ;
    rxc.mem_block_symbols = 64;        // 1 HW block; the 256-symbol user buffer fills via ping-pong
    if (rmt_new_rx_channel(&rxc, &s_rx) != ESP_OK) { end(); return false; }

    // Hold the RX line at a defined level when no transceiver drives it, so a
    // floating pin cannot generate spurious edges (and spurious receive-done
    // events). Pull-up, as requested: an unconnected input idles high rather than
    // floating when VPW is enabled.
    gpio_set_pull_mode((gpio_num_t)rxPin, GPIO_PULLUP_ONLY);

    rmt_rx_event_callbacks_t cbs = {};
    cbs.on_recv_done = rxDoneCb;
    rmt_rx_register_event_callbacks(s_rx, &cbs, nullptr);

    if (rmt_enable(s_tx) != ESP_OK || rmt_enable(s_rx) != ESP_OK) { end(); return false; }

    s_ready = true;
    Serial.printf("[VPW] RMT PHY ready (TX=GPIO%u, RX=GPIO%u, 10400 bps J1850-VPW)\n", txPin, rxPin);
    return true;
}

void VpwPhy::end() {
    longRxEnd();
    s_ready = false;
    s_armed = false;
    if (s_simple) { rmt_del_encoder(s_simple); s_simple = nullptr; }
    if (s_tx)   { rmt_disable(s_tx); rmt_del_channel(s_tx); s_tx = nullptr; }
    if (s_rx)   { rmt_disable(s_rx); rmt_del_channel(s_rx); s_rx = nullptr; }
    if (s_copy) { rmt_del_encoder(s_copy); s_copy = nullptr; }
    if (s_rxQ)  { vQueueDelete(s_rxQ); s_rxQ = nullptr; }
}

// Pack an ordered pulse list (level,duration) into rmt_symbol_word_t[] (2 per symbol).
// eofLvl = pad level for the trailing EOF/idle period (HIGH when emulating an inverter).
static size_t packSymbols(const uint8_t* lvl, const uint16_t* dur, size_t nPulses,
                          rmt_symbol_word_t* out, uint8_t eofLvl) {
    size_t ns = 0;
    for (size_t i = 0; i < nPulses; i += 2) {
        rmt_symbol_word_t s = {};
        s.level0 = lvl[i]; s.duration0 = dur[i];
        if (i + 1 < nPulses) { s.level1 = lvl[i + 1]; s.duration1 = dur[i + 1]; }
        else                 { s.level1 = eofLvl;     s.duration1 = VPW_EOF_US; } // trailing EOF (idle level)
        out[ns++] = s;
    }
    return ns;
}

bool VpwPhy::send(const uint8_t* msg, uint8_t len) {
    if (!s_ready || len == 0 || len > VPW_MAX_BYTES - 1) return false;

    uint8_t frame[VPW_MAX_BYTES];
    memcpy(frame, msg, len);
    frame[len] = crc8(msg, len);       // append J1850 CRC-8
    uint8_t flen = len + 1;

    uint8_t  lvl[VPW_MAX_PULSES];
    uint16_t dur[VPW_MAX_PULSES];
    size_t   k = 0;
    lvl[k] = 1; dur[k] = VPW_SOF_US; k++;               // SOF (active)

    size_t bitIndex = 0;
    for (uint8_t bi = 0; bi < flen; bi++) {
        for (int b = 7; b >= 0; b--) {                  // MSB first
            uint8_t bit = (frame[bi] >> b) & 1;
            // Pulses alternate starting from the active SOF, so data bit 0 is a
            // PASSIVE pulse, bit 1 active, etc.  (bitIndex even -> passive).
            uint8_t active = (bitIndex & 1) ? 1 : 0;
            uint16_t d;
            if (active) d = bit ? VPW_SHORT_US : VPW_LONG_US;   // active: 1=short,0=long
            else        d = bit ? VPW_LONG_US  : VPW_SHORT_US;  // passive:1=long, 0=short
            lvl[k] = active; dur[k] = d; k++;
            bitIndex++;
        }
    }

    // Build the LOGICAL VPW waveform (active=1, passive/EOF/idle=0); the RMT's invert_out flips
    // it at the pad, so these logical-0 EOF/idle levels come out HIGH on the TX pin.
    rmt_symbol_word_t syms[VPW_MAX_SYMS];
    size_t ns = packSymbols(lvl, dur, k, syms, 0 /*logical passive EOF -> pad HIGH when inverted*/);

    rmt_transmit_config_t tc = {};
    tc.loop_count = 0;
    tc.flags.eot_level = 0;                // logical passive after the frame -> pad HIGH (inverted)
    if (rmt_transmit(s_tx, s_copy, syms, ns * sizeof(rmt_symbol_word_t), &tc) != ESP_OK) return false;
    rmt_tx_wait_all_done(s_tx, 100);
    s_txFrames++;
    return true;
}

int VpwPhy::recv(uint8_t* out, uint8_t maxLen, uint32_t timeoutMs) {
    if (!s_ready) return -1;

    // Arm a receive only when one is not already pending. Re-arming a channel that
    // is still armed (e.g. after a wait timeout) returns an error and, if looped on,
    // floods the log and starves the system - the bug that hung the Web UI in b3.
    if (!s_armed) {
        rmt_receive_config_t rc = {};
        rc.signal_range_min_ns = VPW_GLITCH_NS;
        rc.signal_range_max_ns = VPW_IDLE_NS;
        esp_err_t e = rmt_receive(s_rx, s_rxbuf, sizeof(s_rxbuf), &rc);
        if (e != ESP_OK) return -3;    // arm failed - caller backs off (does NOT spin)
        s_armed = true;
    }

    uint32_t nsyms = 0;
    if (xQueueReceive(s_rxQ, &nsyms, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) return -1; // still armed; wait again next call
    s_armed = false;                   // the armed receive completed (done event consumed)
    if (nsyms == 0) return -2;

    // Flatten symbols into an ordered (level,duration) pulse list.
    static uint8_t  plvl[VPW_RX_SYMS * 2];
    static uint16_t pdur[VPW_RX_SYMS * 2];
    size_t np = 0;
    for (uint32_t i = 0; i < nsyms && np + 2 < sizeof(pdur) / sizeof(pdur[0]); i++) {
        if (s_rxbuf[i].duration0) { plvl[np] = s_rxbuf[i].level0; pdur[np] = s_rxbuf[i].duration0; np++; }
        if (s_rxbuf[i].duration1) { plvl[np] = s_rxbuf[i].level1; pdur[np] = s_rxbuf[i].duration1; np++; }
    }
    if (s_invert) for (size_t i = 0; i < np; i++) plvl[i] ^= 1;   // inverting transceiver: active<->passive

    // Find SOF: first active pulse (level 1) of SOF length.
    size_t p = 0;
    while (p < np && !(plvl[p] == 1 && pdur[p] >= VPW_SOF_MIN)) p++;
    if (p >= np) return -2;
    p++;                                   // first data pulse follows SOF

    uint8_t bytes[VPW_MAX_BYTES]; uint8_t nb = 0;
    uint8_t cur = 0; int bits = 0;
    size_t bitIndex = 0;
    for (; p < np; p++) {
        uint8_t active = plvl[p];
        uint16_t d = pdur[p];
        if (!active && d >= VPW_EOD_MIN) break;          // EOD/EOF
        bool isLong = d > VPW_SHORTLONG_TH;
        uint8_t bit;
        if (active) bit = isLong ? 0 : 1;                // active: long=0, short=1
        else        bit = isLong ? 1 : 0;                // passive:long=1, short=0
        cur = (uint8_t)((cur << 1) | bit);
        if (++bits == 8) { if (nb < VPW_MAX_BYTES) bytes[nb++] = cur; cur = 0; bits = 0; }
        bitIndex++;
        (void)bitIndex;
    }
    if (nb < 2) return -2;                               // need at least 1 data byte + CRC

    uint8_t rxCrc = bytes[nb - 1];
    uint8_t calc  = crc8(bytes, nb - 1);
    if (rxCrc != calc) { s_rxCrcErr++; return -2; }

    uint8_t outLen = nb - 1;
    if (outLen > maxLen) outLen = maxLen;
    memcpy(out, bytes, outLen);
    s_rxFrames++;
    return outLen;
}

// =============================================================================================================
// Long frames (ECM map backup/restore)
// =============================================================================================================
uint32_t VpwPhy::longRxOverflows() { return s_ringOvf; }
bool     VpwPhy::longRxActive()    { return s_ring != nullptr && s_capChan != nullptr; }

bool VpwPhy::sendLong(const uint8_t* msg, uint16_t len) {
    if (!s_ready || !s_simple || !msg || len == 0 || len > VPW_LONG_MAX_TX) return false;
    s_txJob.msg = msg; s_txJob.n = len; s_txJob.crc = vpwlCrc8(msg, len);
    s_txJob.pulses = vpwlPulseCount((uint16_t)(len + 1));
    rmt_transmit_config_t tc = {};
    tc.loop_count = 0;
    tc.flags.eot_level = 0;                // logical passive after the frame -> pad HIGH (inverted)
    if (s_ring) { s_tail = s_head; s_dec.reset(); }   // a new exchange starts: drop anything left over
    s_txBusy = true;
    if (rmt_transmit(s_tx, s_simple, &s_txJob, sizeof(s_txJob), &tc) != ESP_OK) { s_txBusy = false; return false; }
    // ~96 us per bit on average, 128 us worst case: (len+1)*8*128 us + margin.
    const int waitMs = 50 + (int)(((uint32_t)(len + 1) * 8u * 128u) / 1000u);
    esp_err_t e = rmt_tx_wait_all_done(s_tx, waitMs);
    s_txBusy = false;
    if (e != ESP_OK) return false;
    s_txFrames++;
    return true;
}

static bool IRAM_ATTR capCb(mcpwm_cap_channel_handle_t ch, const mcpwm_capture_event_data_t* e, void* ctx) {
    (void)ch; (void)ctx;
    s_lastEdgeUs = (uint32_t)esp_timer_get_time();
    if (s_txBusy || !s_ring) return false;                     // our own echo: not a frame from the ECM
    const uint32_t h = s_head;
    if ((uint32_t)(h - s_tail) >= VPW_RING_N) { s_ringOvf = s_ringOvf + 1; return false; }
    const uint32_t padHigh = (e->cap_edge == MCPWM_CAP_EDGE_POS) ? 1u : 0u;
    s_ring[h & (VPW_RING_N - 1)] = (e->cap_value & ~1u) | padHigh;
    s_head = h + 1;
    return false;
}

bool VpwPhy::longRxBegin() {
    if (!s_ready || s_rxPin == 0xFF) return false;
    if (longRxActive()) return true;
    s_ring = (uint32_t*)heap_caps_malloc(VPW_RING_N * sizeof(uint32_t), MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
    if (!s_ring) { Serial.println("[VPW] long RX: no memory for the edge ring"); return false; }
    s_head = 0; s_tail = 0; s_ringOvf = 0;

    esp_err_t e = ESP_FAIL;
    for (int g = 0; g < 2 && e != ESP_OK; g++) {
        mcpwm_capture_timer_config_t tc = {};
        tc.group_id = g;
        tc.clk_src = MCPWM_CAPTURE_CLK_SRC_DEFAULT;
        tc.resolution_hz = 80 * 1000 * 1000;     // ESP32: the capture timer runs straight off the 80 MHz APB clock
        e = mcpwm_new_capture_timer(&tc, &s_capTimer);
    }
    if (e != ESP_OK) { Serial.printf("[VPW] long RX: capture timer failed (%d)\n", (int)e); longRxEnd(); return false; }
    uint32_t res = 0;
    if (mcpwm_capture_timer_get_resolution(s_capTimer, &res) == ESP_OK && res >= 1000000) s_capTpu = res / 1000000;
    else s_capTpu = 80;

    mcpwm_capture_channel_config_t cc = {};
    cc.gpio_num = s_rxPin;
    cc.prescale = 1;
    cc.flags.pos_edge = 1;
    cc.flags.neg_edge = 1;
    cc.flags.pull_up = 1;                         // same idle as the RMT RX pin
    e = mcpwm_new_capture_channel(s_capTimer, &cc, &s_capChan);
    if (e != ESP_OK) { Serial.printf("[VPW] long RX: capture channel failed (%d)\n", (int)e); longRxEnd(); return false; }
    mcpwm_capture_event_callbacks_t cbs = {};
    cbs.on_cap = capCb;
    if (mcpwm_capture_channel_register_event_callbacks(s_capChan, &cbs, nullptr) != ESP_OK ||
        mcpwm_capture_channel_enable(s_capChan) != ESP_OK ||
        mcpwm_capture_timer_enable(s_capTimer) != ESP_OK ||
        mcpwm_capture_timer_start(s_capTimer) != ESP_OK) {
        Serial.println("[VPW] long RX: capture start failed"); longRxEnd(); return false;
    }
    s_dec.init(s_decBuf, sizeof(s_decBuf), s_capTpu);
    Serial.printf("[VPW] long RX on GPIO%u (MCPWM capture, %u ticks/us)\n", s_rxPin, (unsigned)s_capTpu);
    return true;
}

void VpwPhy::longRxEnd() {
    if (s_capChan) {
        mcpwm_capture_channel_disable(s_capChan);
        mcpwm_del_capture_channel(s_capChan);
        s_capChan = nullptr;
    }
    if (s_capTimer) {
        mcpwm_capture_timer_stop(s_capTimer);
        mcpwm_capture_timer_disable(s_capTimer);
        mcpwm_del_capture_timer(s_capTimer);
        s_capTimer = nullptr;
    }
    if (s_ring) { uint32_t* r = s_ring; s_ring = nullptr; heap_caps_free((void*)r); }
    if (s_rxPin != 0xFF) gpio_set_pull_mode((gpio_num_t)s_rxPin, GPIO_PULLUP_ONLY);   // as VpwPhy::begin() left it
}

// A completed frame of n bytes (message + CRC) is in s_decBuf: check the CRC and hand it out.
static int longDeliver(int n, uint8_t* out, uint16_t maxLen) {
    if (n < 2) return -2;
    if (vpwlCrc8(s_decBuf, (uint16_t)(n - 1)) != s_decBuf[n - 1]) { s_rxCrcErr++; return -2; }
    uint16_t len = (uint16_t)(n - 1);
    if (len > maxLen) len = maxLen;
    memcpy(out, s_decBuf, len);
    s_rxFrames++;
    return len;
}

int VpwPhy::recvLong(uint8_t* out, uint16_t maxLen, uint32_t timeoutMs) {
    if (!longRxActive()) return -3;
    const uint32_t t0 = millis();
    for (;;) {
        while (s_tail != s_head) {
            const uint32_t v = s_ring[s_tail & (VPW_RING_N - 1)];
            s_tail = s_tail + 1;
            const uint8_t padHigh = (uint8_t)(v & 1u);
            const uint8_t active  = s_invert ? (uint8_t)!padHigh : padHigh;
            int r = s_dec.edge(v & ~1u, active);
            if (r > 0) return longDeliver(r, out, maxLen);
            if (r < 0) return -2;
        }
        int r = s_dec.idle((uint32_t)esp_timer_get_time() - s_lastEdgeUs);
        if (r > 0) return longDeliver(r, out, maxLen);
        if (r < 0) return -2;
        if ((uint32_t)(millis() - t0) >= timeoutMs) return -1;
        vTaskDelay(1);
    }
}
