/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file ecm_flash.cpp
 * @brief ECM calibration-map backup / restore (original CAN protocol). See ecm_flash.h and
 *        section numbers quoted below are those of the CAN map protocol specification.
 */
#include "ecm_flash.h"
#include "ecm_flash_stubs.h"
#include "uds_handler.h"
#include "can_driver.h"
#include "can_ecm_algo.h"
#include "config.h"
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <new>

// ---------------------------------------------------------------------------------------------------------------
// Status (read by the web server, written by the engine)
// ---------------------------------------------------------------------------------------------------------------
static portMUX_TYPE s_stMux = portMUX_INITIALIZER_UNLOCKED;
static struct {
    bool     running;
    bool     done;
    bool     ok;
    char     op[8];          // "backup" | "restore"
    char     phase[40];
    uint8_t  pct;
    uint16_t ecuVersion;
    uint8_t  nrc;
    char     message[120];
} s_st;

static void stSet(const char *phase, int pct) {
    portENTER_CRITICAL(&s_stMux);
    if (phase) { strncpy(s_st.phase, phase, sizeof(s_st.phase) - 1); s_st.phase[sizeof(s_st.phase) - 1] = 0; }
    if (pct >= 0) s_st.pct = (uint8_t)(pct > 100 ? 100 : pct);
    portEXIT_CRITICAL(&s_stMux);
    if (phase) Serial.printf("[ECM-MAP] %s (%d%%)\n", phase, pct);
}
static void stMsg(const char *m) {
    portENTER_CRITICAL(&s_stMux);
    strncpy(s_st.message, m ? m : "", sizeof(s_st.message) - 1); s_st.message[sizeof(s_st.message) - 1] = 0;
    portEXIT_CRITICAL(&s_stMux);
}
static bool stBegin(const char *op) {
    bool ok = false;
    portENTER_CRITICAL(&s_stMux);
    if (!s_st.running) {
        memset(&s_st, 0, sizeof(s_st));
        s_st.running = true;
        strncpy(s_st.op, op, sizeof(s_st.op) - 1);
        ok = true;
    }
    portEXIT_CRITICAL(&s_stMux);
    return ok;
}
static void stEnd(bool ok, const char *msg) {
    portENTER_CRITICAL(&s_stMux);
    s_st.ok = ok; s_st.done = true; s_st.running = false;
    if (msg) { strncpy(s_st.message, msg, sizeof(s_st.message) - 1); s_st.message[sizeof(s_st.message) - 1] = 0; }
    portEXIT_CRITICAL(&s_stMux);
    Serial.printf("[ECM-MAP] END ok=%d: %s\n", ok, msg ? msg : "");
}

bool EcmFlash::isRunning() { return s_st.running; }

void EcmFlash::statusJson(char *buf, size_t n) {
    char msg[sizeof(s_st.message)], phase[sizeof(s_st.phase)], op[sizeof(s_st.op)];
    bool running, done, ok; uint8_t pct, nrc; uint16_t ver;
    portENTER_CRITICAL(&s_stMux);
    running = s_st.running; done = s_st.done; ok = s_st.ok; pct = s_st.pct; nrc = s_st.nrc; ver = s_st.ecuVersion;
    memcpy(msg, s_st.message, sizeof(msg)); memcpy(phase, s_st.phase, sizeof(phase)); memcpy(op, s_st.op, sizeof(op));
    portEXIT_CRITICAL(&s_stMux);
    for (char *p = msg; *p; p++) if (*p == '"' || *p == '\\' || (uint8_t)*p < 0x20) *p = ' ';
    snprintf(buf, n, "{\"ok\":%s,\"running\":%s,\"done\":%s,\"op\":\"%s\",\"phase\":\"%s\",\"pct\":%u,\"ecu_version\":%u,\"nrc\":%u,\"message\":\"%s\"}",
             ok ? "true" : "false", running ? "true" : "false", done ? "true" : "false", op, phase, pct, ver, nrc, msg);
}

// ---------------------------------------------------------------------------------------------------------------
// Raw CAN / ISO-TP transport (section 3): DLC 8 always, padding ALWAYS 00, Flow Control "30 00 00" after a First Frame.
// ---------------------------------------------------------------------------------------------------------------
static const uint32_t REQ_ID = 0x7E0;
static QueueHandle_t  s_q = nullptr;

static void txFrame(const uint8_t *f8) { CanDriver::transmit(REQ_ID, false, false, 8, f8); }

static bool rxFrame(uint8_t *f8, uint32_t ms) {
    twai_message_t m;
    if (xQueueReceive(s_q, &m, pdMS_TO_TICKS(ms)) != pdTRUE) return false;
    memset(f8, 0, 8);
    memcpy(f8, m.data, m.data_length_code > 8 ? 8 : m.data_length_code);
    return true;
}
static void flushQ() { twai_message_t m; while (xQueueReceive(s_q, &m, 0) == pdTRUE) {} }

/** Sends one ISO-TP message (SF <= 7 bytes, else FF + CFs honouring the peer's Flow Control). gapMs = pause between CFs. */
static bool isoSend(const uint8_t *p, uint16_t n, uint32_t gapMs) {
    uint8_t f[8] = {0};
    if (n <= 7) { f[0] = (uint8_t)n; memcpy(f + 1, p, n); txFrame(f); return true; }
    f[0] = (uint8_t)(0x10 | (n >> 8)); f[1] = (uint8_t)(n & 0xFF); memcpy(f + 2, p, 6);
    txFrame(f);
    uint16_t pos = 6; uint8_t sn = 1; int bs = -1; uint8_t stmin = 0; int sent = 0;
    while (pos < n) {
        if (bs < 0 || (bs > 0 && sent >= bs)) {
            uint8_t fc[8]; uint32_t t0 = millis(); bool got = false;
            while (millis() - t0 < 1000) {
                if (!rxFrame(fc, 1000 - (millis() - t0))) break;
                if ((fc[0] >> 4) != 3) continue;
                if ((fc[0] & 0xF) == 1) { t0 = millis(); continue; }      // WAIT
                if ((fc[0] & 0xF) != 0) return false;                     // overflow / abort
                got = true; break;
            }
            if (!got) { Serial.println("[ECM-MAP] no Flow Control from the ECM"); return false; }
            bs = fc[1]; stmin = fc[2]; sent = 0;
        }
        memset(f, 0, 8);
        f[0] = (uint8_t)(0x20 | (sn & 0x0F));
        uint16_t c = (uint16_t)((n - pos) > 7 ? 7 : (n - pos));
        memcpy(f + 1, p + pos, c);
        txFrame(f);
        pos += c; sn++; sent++;
        if (pos < n) {
            uint32_t w = gapMs;
            if (stmin <= 0x7F && stmin > w) w = stmin;
            if (w) delay(w);
        }
    }
    return true;
}

/** Receives one ISO-TP message (answers a First Frame with Flow Control 30 00 00). false = timeout / sequence / overflow. */
static bool isoRecv(uint8_t *buf, uint16_t max, uint16_t &len, uint32_t timeoutMs) {
    len = 0;
    uint32_t t0 = millis();
    uint8_t f[8];
    for (;;) {
        uint32_t el = millis() - t0;
        if (el >= timeoutMs || !rxFrame(f, timeoutMs - el)) return false;
        uint8_t t = f[0] >> 4;
        if (t == 0) {
            uint8_t n = f[0] & 0x0F;
            if (n < 1 || n > 7 || n > max) continue;
            memcpy(buf, f + 1, n); len = n; return true;
        }
        if (t == 1) {
            uint16_t n = (uint16_t)(((f[0] & 0x0F) << 8) | f[1]);
            if (n > max) return false;
            uint16_t have = n < 6 ? n : 6;
            memcpy(buf, f + 2, have);
            static const uint8_t FC[8] = {0x30, 0, 0, 0, 0, 0, 0, 0};
            txFrame(FC);
            uint8_t sn = 1;
            while (have < n) {
                if (!rxFrame(f, 1000)) { Serial.printf("[ECM-MAP] CF timeout %u/%u\n", have, n); return false; }
                if (f[0] != (uint8_t)(0x20 | (sn & 0x0F))) { Serial.printf("[ECM-MAP] CF sequence error %02X\n", f[0]); return false; }
                uint16_t c = (uint16_t)((n - have) > 7 ? 7 : (n - have));
                memcpy(buf + have, f + 1, c); have += c; sn++;
            }
            len = n; return true;
        }
        // anything else (stray FC) is ignored
    }
}

/** UDS request / response. +1 positive, 0 negative (nrc set), -1 no usable answer. NRC 0x78 extends the wait up to 10 s. */
static int udsReq(const uint8_t *req, uint16_t rl, uint8_t *rsp, uint16_t max, uint16_t &rlen, uint32_t timeoutMs, uint8_t *nrc = nullptr) {
    if (nrc) *nrc = 0;
    flushQ();
    if (!isoSend(req, rl, 3)) return -1;
    uint32_t t0 = millis();
    for (;;) {
        if (!isoRecv(rsp, max, rlen, timeoutMs)) return -1;
        if (rlen >= 3 && rsp[0] == 0x7F && rsp[1] == req[0] && rsp[2] == 0x78) {
            if (millis() - t0 > 10000) return -1;
            continue;
        }
        break;
    }
    if (rlen >= 3 && rsp[0] == 0x7F) { if (nrc) *nrc = rsp[2]; return 0; }
    return (rlen >= 1 && rsp[0] == (uint8_t)(req[0] + 0x40)) ? 1 : -1;
}

// ---------------------------------------------------------------------------------------------------------------
// Job environment: bus lock + raw capture + TesterPresent off, released in the destructor
// ---------------------------------------------------------------------------------------------------------------
struct Env {
    bool held = false, tp = false;
    uint32_t tpTarget = 0;
    bool diag = false;
    bool begin() {
        if (!UdsHandler::lockBus(5000)) return false;
        s_q = xQueueCreate(96, sizeof(twai_message_t));
        if (!s_q) { UdsHandler::unlockBus(); return false; }
        tp = UdsHandler::isTesterPresentEnabled(); tpTarget = UdsHandler::getTesterPresentTarget();
        if (tp) UdsHandler::setTesterPresent(false);
        diag = UdsHandler::isDiagnosticSequenceActive();
        UdsHandler::setDiagnosticSequenceActive(true);
        UdsHandler::rawCaptureBegin(s_q);
        held = true;
        return true;
    }
    void end() {
        if (!held) return;
        UdsHandler::rawCaptureEnd();
        QueueHandle_t q = s_q; s_q = nullptr;
        if (q) vQueueDelete(q);
        UdsHandler::setDiagnosticSequenceActive(diag);
        if (tp && tpTarget) UdsHandler::setTesterPresent(true, tpTarget);
        UdsHandler::unlockBus();
        held = false;
    }
};
static Env s_env;     // the HTTP task for a backup, or the restore task, owns it while a job runs

// ---------------------------------------------------------------------------------------------------------------
// ROM phase: identification + SecurityAccess (section 4)
// ---------------------------------------------------------------------------------------------------------------
struct Ident {
    uint8_t  ea[28], f4[12], ec[24], e8[12];
    uint8_t  eaLen, f4Len, ecLen, e8Len;
    uint16_t version;
    uint8_t  f1e8[8];
    uint8_t  table, flag;
};

static bool readDid(uint16_t did, uint8_t *out, uint8_t outMax, uint8_t &outLen, uint8_t *nrc = nullptr) {
    uint8_t req[3] = {0x22, (uint8_t)(did >> 8), (uint8_t)did};
    uint8_t rsp[40]; uint16_t rl = 0;
    outLen = 0;
    int r = udsReq(req, 3, rsp, sizeof(rsp), rl, 700, nrc);
    if (r != 1 || rl < 3) return false;
    outLen = (uint8_t)(rl > outMax ? outMax : rl);
    memcpy(out, rsp, outLen);
    return true;
}

static bool romIdentify(Ident &id, char *err, size_t errLen) {
    memset(&id, 0, sizeof(id));
    uint8_t rsp[16]; uint16_t rl = 0; uint8_t nrc = 0;
    const uint8_t s10[2] = {0x10, 0x03};
    if (udsReq(s10, 2, rsp, sizeof(rsp), rl, 700, &nrc) != 1) { snprintf(err, errLen, "ECM did not accept session 10 03 (NRC 0x%02X) - ignition on?", nrc); return false; }
    uint8_t f5[8], f5l = 0;
    if (!readDid(0xF1F5, f5, sizeof(f5), f5l) || f5l < 5) { snprintf(err, errLen, "cannot read the ECU version (DID F1F5)"); return false; }
    id.version = (uint16_t)((f5[3] << 8) | f5[4]);
    if (!readDid(0xF1EA, id.ea, sizeof(id.ea), id.eaLen) || id.eaLen < 4) { snprintf(err, errLen, "cannot read the hardware part number (DID F1EA)"); return false; }
    if (!readDid(0xF1F4, id.f4, sizeof(id.f4), id.f4Len) || id.f4Len < 5) { snprintf(err, errLen, "cannot read DID F1F4 (key flag)"); return false; }
    readDid(0xF1EC, id.ec, sizeof(id.ec), id.ecLen);                   // optional (table selection only)
    const bool f1e8ok = readDid(0xF1E8, id.e8, sizeof(id.e8), id.e8Len) && id.e8Len >= 11;
    if (!f1e8ok) {
        if (id.version >= 256) { snprintf(err, errLen, "cannot read DID F1E8"); return false; }
        id.e8Len = 0;                                                  // old HCS12 ECM: no F1E8 -> nothing to write back later
    } else memcpy(id.f1e8, id.e8 + 3, 8);
    id.flag  = id.f4[4];
    id.table = ecmSelectSecurityTable(id.ea, id.eaLen, id.f4, id.f4Len, id.ec, id.ecLen);
    portENTER_CRITICAL(&s_stMux); s_st.ecuVersion = id.version; portEXIT_CRITICAL(&s_stMux);
    Serial.printf("[ECM-MAP] ECU version %u, key table %u, flag 0x%02X, F1E8=%02X%02X%02X%02X%02X%02X%02X%02X\n", id.version, id.table, id.flag,
                  id.f1e8[0], id.f1e8[1], id.f1e8[2], id.f1e8[3], id.f1e8[4], id.f1e8[5], id.f1e8[6], id.f1e8[7]);
    return true;
}

/** 27 01 -> seed, 27 02 -> key (a 00 00 seed means already unlocked). `needNewSeed=false` re-sends the key of `seed` (prelude). */
static bool romSeed(uint8_t *seed, uint8_t &seedLen, uint8_t &nrc) {
    const uint8_t q[2] = {0x27, 0x01};
    uint8_t rsp[16]; uint16_t rl = 0;
    if (udsReq(q, 2, rsp, sizeof(rsp), rl, 700, &nrc) != 1 || rl < 4) return false;
    seedLen = (uint8_t)(rl - 2 > 8 ? 8 : rl - 2);
    memcpy(seed, rsp + 2, seedLen);
    return true;
}
static bool romKey(const Ident &id, const uint8_t *seed, uint8_t seedLen, uint8_t &nrc) {
    uint8_t key[8]; uint8_t kl = 0;
    if (!ecmComputeSecurityKeyTable(id.table, id.flag, seed, seedLen, key, &kl)) return false;
    uint8_t req[10] = {0x27, 0x02}; memcpy(req + 2, key, kl);
    uint8_t rsp[16]; uint16_t rl = 0;
    return udsReq(req, (uint16_t)(2 + kl), rsp, sizeof(rsp), rl, 700, &nrc) == 1;
}
static bool romUnlock(const Ident &id, char *err, size_t errLen) {
    uint8_t seed[8], sl = 0, nrc = 0;
    if (!romSeed(seed, sl, nrc)) { snprintf(err, errLen, "SecurityAccess: seed request failed (NRC 0x%02X)", nrc); return false; }
    bool zero = true; for (uint8_t i = 0; i < sl; i++) if (seed[i]) zero = false;
    if (zero) return true;
    if (!romKey(id, seed, sl, nrc)) {
        snprintf(err, errLen, "SecurityAccess: key rejected / unknown seed %02X%02X (NRC 0x%02X)", seed[0], sl > 1 ? seed[1] : 0, nrc);
        return false;
    }
    return true;
}

static bool sessionReq(uint8_t s, uint8_t &nrc) {
    const uint8_t r[2] = {0x10, s}; uint8_t rsp[12]; uint16_t rl = 0;
    return udsReq(r, 2, rsp, sizeof(rsp), rl, 700, &nrc) == 1;
}
static bool writeF1E8(const uint8_t *v8, uint8_t &nrc) {
    uint8_t req[11] = {0x2E, 0xF1, 0xE8}; memcpy(req + 3, v8, 8);
    uint8_t rsp[12]; uint16_t rl = 0;
    return udsReq(req, 11, rsp, sizeof(rsp), rl, 1500, &nrc) == 1;
}

// ---------------------------------------------------------------------------------------------------------------
// After the job: the ECM resets by itself; wait, then 10 03 / 27 / 2E F1E8 <original> (sections 6.6 / 7.7)
// ---------------------------------------------------------------------------------------------------------------
struct FinishArgs { Ident id; };

static void finishTask(void *arg) {
    FinishArgs *fa = (FinishArgs *)arg;
    stSet("ECM rebooting (~25 s)", 92);
    bool ok = false; char note[100] = "";
    if (s_env.begin()) {
        for (int i = 0; i < 25; i++) { delay(1000); stSet(nullptr, 92 + i / 6); }       // the original tool waits ~22 s
        uint8_t nrc = 0; bool up = false;
        for (uint32_t t0 = millis(); millis() - t0 < 120000 && !up; ) {
            up = sessionReq(0x03, nrc);
            if (!up) delay(1000);
        }
        if (!up) snprintf(note, sizeof(note), "ECM did not answer after the reset - restore F1E8 manually");
        else {
            stSet("restoring DID F1E8", 97);
            uint8_t seed[8], sl = 0;
            uint8_t cur[12]; uint8_t cl = 0;
            bool unl = romSeed(seed, sl, nrc);                  // spec 6.6 order: 10 03 / 27 01 / 22 F1E8 / 27 02 / 2E F1E8
            readDid(0xF1E8, cur, sizeof(cur), cl);
            if (unl) { bool zero = true; for (uint8_t i = 0; i < sl; i++) if (seed[i]) zero = false; if (!zero) unl = romKey(fa->id, seed, sl, nrc); }
            if (fa->id.e8Len == 0) ok = true;                   // no F1E8 on this ECM
            else if (unl && writeF1E8(fa->id.f1e8, nrc)) ok = true;
            else snprintf(note, sizeof(note), "F1E8 write-back failed (NRC 0x%02X)", nrc);
        }
        s_env.end();
    } else snprintf(note, sizeof(note), "bus busy - F1E8 not restored");
    char msg[120];
    portENTER_CRITICAL(&s_stMux); strncpy(msg, s_st.message, sizeof(msg) - 1); msg[sizeof(msg) - 1] = 0; portEXIT_CRITICAL(&s_stMux);
    if (!ok) { size_t l = strlen(msg); snprintf(msg + l, sizeof(msg) - l, " | WARNING: %s", note); }
    bool jobOk;
    portENTER_CRITICAL(&s_stMux); jobOk = s_st.ok; portEXIT_CRITICAL(&s_stMux);
    stSet("finished", 100);
    stEnd(jobOk, msg);
    delete fa;
    vTaskDelete(nullptr);
}

static void startFinish(const Ident &id) {
    FinishArgs *fa = new (std::nothrow) FinishArgs{};
    if (fa) {
        fa->id = id;
        if (xTaskCreate(finishTask, "ecmFin", 5120, fa, 3, nullptr) == pdPASS) return;
        delete fa;
    }
    stEnd(true, "done (F1E8 not restored: no memory for the finish task)");
}

// ---------------------------------------------------------------------------------------------------------------
// flash program download (section 5.3)
// ---------------------------------------------------------------------------------------------------------------
enum StubKind { STUB_S12X = 0, STUB_2011_READ = 1, STUB_2011_WRITE = 2 };
static bool stubDownload(uint16_t version, StubKind kind, char *err, size_t errLen) {
    const uint8_t *prog, *reqP; uint16_t progLen, reqLen = 11;
    if (kind == STUB_2011_READ)       { prog = ECM_STUB_2011R; progLen = sizeof(ECM_STUB_2011R); reqP = ECM_STUB_REQ_2011R; }
    else if (kind == STUB_2011_WRITE) { prog = ECM_STUB_2011W; progLen = sizeof(ECM_STUB_2011W); reqP = ECM_STUB_REQ_2011W; }
    else {
        const bool y2020 = (version == 921 || version == 941 || version == 942);
        prog = y2020 ? ECM_STUB_2020 : ECM_STUB_2014; progLen = sizeof(ECM_STUB_2014); reqP = ECM_STUB_REQ;
    }
    uint8_t rsp[16]; uint16_t rl = 0; uint8_t nrc = 0;
    uint8_t req[11]; memcpy_P(req, reqP, reqLen);
    int r = udsReq(req, reqLen, rsp, sizeof(rsp), rl, 2000, &nrc);               // 34 00 44 ... -> 74 20 01 02
    if (r != 1) { snprintf(err, errLen, "RequestDownload refused (%s 0x%02X)", r == 0 ? "NRC" : "no reply", nrc); return false; }
    flushQ();
    if (!isoSend(prog, progLen, 10)) { snprintf(err, errLen, "program download failed (no Flow Control)"); return false; }
    if (!isoRecv(rsp, sizeof(rsp), rl, 10000) || rl < 2 || rsp[0] != 0x76 || rsp[1] != 0x01) {
        snprintf(err, errLen, "program download not acknowledged"); return false;
    }
    if (kind == STUB_S12X) {                    // 4 start-up frames (register dump, ignored) ~10 ms apart
        uint8_t f[8];
        for (int i = 0; i < 4; i++) if (!rxFrame(f, 500)) break;
    }                                           // the 2011 programs start silently
    delay(300);                                 // ~180 ms of silence before the first request
    flushQ();
    return true;
}

// ---------------------------------------------------------------------------------------------------------------
// Image header (section 8)
// ---------------------------------------------------------------------------------------------------------------
const char *EcmFlash::checkImage(const uint8_t *img, uint16_t len, uint16_t &span, uint16_t &version) {
    span = 0; version = 0;
    if (len < 0x18) return "image shorter than the 24-byte header";
    if (img[2] != 0x00 || img[3] != 0x02) return "header type (bytes 2..3) is not 0x0002";
    uint32_t start = ((uint32_t)img[4] << 24) | ((uint32_t)img[5] << 16) | ((uint32_t)img[6] << 8) | img[7];
    uint32_t end   = ((uint32_t)img[8] << 24) | ((uint32_t)img[9] << 16) | ((uint32_t)img[10] << 8) | img[11];
    uint32_t sp = end - start + 1;
    if (start == 0x007F4000UL) { if (end < start || (sp != 0x2800 && sp != 0x4000)) return "S12X map span must be 0x2800 or 0x4000 bytes"; }
    else if (start == 0x000F8000UL) { if (end < start || sp < 0x100 || sp > 0x4000) return "old-CAN map span must be 0x100..0x4000 bytes"; }
    else return "map start is neither 0x007F4000 (S12X) nor 0x000F8000 (old CAN)";
    if (len < sp) return "image shorter than the span in its header";
    uint16_t sum = 0;
    for (uint32_t i = 2; i < sp; i++) sum = (uint16_t)(sum + img[i]);
    if ((uint16_t)(((img[0] << 8) | img[1]) + sum) != 0) return "header checksum is wrong";
    span = (uint16_t)sp; version = (uint16_t)((img[0x10] << 8) | img[0x11]);
    return "";
}

static inline bool isOld(uint16_t ver) { return ver < 256; }     // ECU 241/242: HCS12 "2011" programs (spec section 10)

// ===============================================================================================================
// BACKUP
// ===============================================================================================================
static Ident s_bkId;     // identification of the running backup (kept between prepare and stream)

bool EcmFlash::backupPrepare(char *msg, size_t msgLen) {
    if (msg && msgLen) msg[0] = 0;
    if (!stBegin("backup")) { snprintf(msg, msgLen, "an ECM map job is already running"); return false; }
    stSet("session + identification", 2);
    if (!s_env.begin()) { stEnd(false, "bus busy"); snprintf(msg, msgLen, "UDS bus busy"); return false; }
    char err[100] = "";
    bool ok = romIdentify(s_bkId, err, sizeof(err));
    if (ok) { stSet("security access", 5); ok = romUnlock(s_bkId, err, sizeof(err)); }
    if (ok) { stSet("downloading flash program to the ECM", 8); ok = stubDownload(s_bkId.version, isOld(s_bkId.version) ? STUB_2011_READ : STUB_S12X, err, sizeof(err)); }
    if (!ok) {
        s_env.end();
        stEnd(false, err);
        snprintf(msg, msgLen, "%s", err);
        return false;
    }
    stSet("reading map", 12);
    return true;
}

static bool readPage(uint8_t hh, uint8_t *data256) {
    uint8_t req[7] = {0x35, 0x00, 0x00, 0x00, 0x7F, hh, 0x00};
    uint8_t rx[272]; uint16_t rl = 0;
    for (uint8_t attempt = 0; attempt < 3; attempt++) {
        flushQ();
        isoSend(req, 7, 3);
        if (isoRecv(rx, sizeof(rx), rl, 2000) && rl == 265 && rx[0] == 0x75 && rx[1] == 0 && rx[2] == 0 && rx[3] == 0 &&
            rx[4] == 0x7F && rx[5] == hh && rx[6] == 0) {
            uint16_t sum = 0; for (uint16_t i = 0; i < 263; i++) sum = (uint16_t)(sum + rx[i]);
            if (sum == (uint16_t)((rx[263] << 8) | rx[264])) { memcpy(data256, rx + 7, 256); return true; }
            Serial.printf("[ECM-MAP] page 7F:%02X checksum error (attempt %u)\n", hh, attempt + 1);
        } else {
            Serial.printf("[ECM-MAP] page 7F:%02X bad/no reply (len %u, attempt %u)\n", hh, rl, attempt + 1);
        }
        delay(100);
    }
    return false;
}

static bool blankPage(const uint8_t *d) {
    bool ff = true, z = true;
    for (uint16_t i = 0; i < 256; i++) { if (d[i] != 0xFF) ff = false; if (d[i] != 0x00) z = false; }
    return ff || z;
}

// ---- old HCS12 "2011" ECMs (spec section 10): read 0x100 bytes per request at linear address 0x0F8000 + n*0x100, no end frame ----
static bool readPage2011(uint32_t addr, uint8_t *data256) {
    uint8_t req[7] = {0x35, 0x20, 0x01, 0x00, (uint8_t)(addr >> 16), (uint8_t)(addr >> 8), (uint8_t)addr};
    uint8_t rx[272]; uint16_t rl = 0;
    for (uint8_t attempt = 0; attempt < 3; attempt++) {
        flushQ();
        isoSend(req, 7, 3);
        if (isoRecv(rx, sizeof(rx), rl, 2000) && rl == 265 && rx[0] == 0x75 && memcmp(rx + 1, req + 1, 6) == 0) {
            uint16_t sum = 0; for (uint16_t i = 0; i < 263; i++) sum = (uint16_t)(sum + rx[i]);
            if (sum == (uint16_t)((rx[263] << 8) | rx[264])) { memcpy(data256, rx + 7, 256); return true; }
            Serial.printf("[ECM-MAP] 2011 page %06lX checksum error (attempt %u)\n", (unsigned long)addr, attempt + 1);
        } else Serial.printf("[ECM-MAP] 2011 page %06lX bad/no reply (len %u, attempt %u)\n", (unsigned long)addr, rl, attempt + 1);
        delay(100);
    }
    return false;
}

static bool backup2011(EcmFlashSink sink, void *ctx, const char *desc, bool withId) {
    // The original tool reads ALL 256 pages 0F:00..0F:FF (linear 0x0F0000..0x0FFFFF), one request every ~112 ms (log, Softail 2011), and the
    // program ends after the last one (watchdog reset). The map starts at 0x0F8000 = page 0x80; the file = 96 pages from there.
    uint8_t page[256];
    bool clientOk = true, fail2 = false, hdrOk = false;
    uint16_t span = 0, sum = 0, hdrWord = 0, pagesRead = 0, pagesSunk = 0;
    for (uint16_t idx = 0; idx < 256 && !fail2; idx++) {
        uint32_t t0 = millis();
        if (!readPage2011(0x0F0000UL + (uint32_t)idx * 256, page)) { fail2 = true; break; }
        pagesRead++;
        stSet(nullptr, 12 + (int)(idx * 78 / 255));
        if (idx >= 0x80 && idx < 0xE0 && clientOk) {
            const uint16_t off = (uint16_t)((idx - 0x80) * 256);
            if (idx == 0x80) {
                uint32_t st = ((uint32_t)page[4] << 24) | ((uint32_t)page[5] << 16) | ((uint32_t)page[6] << 8) | page[7];
                uint32_t en = ((uint32_t)page[8] << 24) | ((uint32_t)page[9] << 16) | ((uint32_t)page[10] << 8) | page[11];
                if (page[2] == 0 && page[3] == 2 && st == 0x0F8000UL && en >= st && (en - st + 1) <= 0x4000) {
                    span = (uint16_t)(en - st + 1); hdrOk = true; hdrWord = (uint16_t)((page[0] << 8) | page[1]);
                }
            }
            if (hdrOk) for (uint16_t i = 0; i < 256; i++) {
                uint16_t o = (uint16_t)(off + i);
                if (o >= 2 && o < span) sum = (uint16_t)(sum + page[i]);
                if (o >= span) page[i] = 0;                         // original map files are zero-padded after the map span
            }
            if (idx == 0xDF && withId) {
                static const char lbl[] = "CSR Download";
                memset(page, 0, 256);
                memcpy(page, lbl, sizeof(lbl));
                if (desc && desc[0]) strncpy((char *)page + sizeof(lbl), desc, 256 - sizeof(lbl) - 1);
            }
            if (sink && !sink(page, 256, ctx)) { clientOk = false; Serial.println("[ECM-MAP] client went away - finishing the read anyway"); }
            else pagesSunk++;
        }
        if (idx < 255) { uint32_t el = millis() - t0; if (el < 100) delay(100 - el); }
    }
    const bool whole = !fail2 && clientOk && pagesSunk == 96;
    char msg[120];
    if (whole) {
        const bool csumOk = hdrOk && (uint16_t)(hdrWord + sum) == 0;
        snprintf(msg, sizeof(msg), "OK (old CAN): 256 pages read, ECU %u, map header %s", s_bkId.version,
                 !hdrOk ? "NOT found at 0F:8000" : (csumOk ? "and checksum valid" : "found but CHECKSUM WRONG"));
    } else snprintf(msg, sizeof(msg), "INCOMPLETE (old CAN): %u/256 pages%s", pagesRead, fail2 ? " (ECM stopped answering)" : " (download aborted)");
    s_env.end();
    stMsg(msg);
    portENTER_CRITICAL(&s_stMux); s_st.ok = whole; portEXIT_CRITICAL(&s_stMux);
    startFinish(s_bkId);                         // the program ends by a watchdog reset; finishTask waits for the ECM to answer again
    return whole;
}

bool EcmFlash::backupStream(EcmFlashSink sink, void *ctx, const char *desc, bool withId) {
    if (isOld(s_bkId.version)) return backup2011(sink, ctx, desc, withId);
    uint8_t page[256];
    bool clientOk = true, windowFail = false;
    uint16_t span = 0, sum = 0, hdrWord = 0; bool hdrOk = false;
    const uint32_t kPageMs = 100;        // the original tool issues one request about every 112 ms
    uint16_t pagesRead = 0, pagesSunk = 0;

    for (uint16_t hh = 0; hh < 256; hh++) {
        const bool inWin = (hh >= 0x40 && hh <= 0x9F);
        if (windowFail && hh < 0xFF) hh = 0xFF;            // still end the ECM program with page FF
        uint32_t t0 = millis();
        bool ok = readPage((uint8_t)hh, page);
        if (!ok) {
            if (inWin) windowFail = true;
            else if (hh == 0xFF) break;
            continue;
        }
        pagesRead++;
        stSet(nullptr, 12 + (int)(hh * 78 / 255));
        if (inWin && clientOk && !windowFail) {
            uint16_t off = (uint16_t)((hh - 0x40) * 256);
            if (hh == 0x40) {
                if (page[2] == 0 && page[3] == 2) {
                    uint32_t st = ((uint32_t)page[4] << 24) | ((uint32_t)page[5] << 16) | ((uint32_t)page[6] << 8) | page[7];
                    uint32_t en = ((uint32_t)page[8] << 24) | ((uint32_t)page[9] << 16) | ((uint32_t)page[10] << 8) | page[11];
                    if (st == 0x7F4000UL && en > st && (en - st + 1) <= 0x6000) { span = (uint16_t)(en - st + 1); hdrOk = true; hdrWord = (uint16_t)((page[0] << 8) | page[1]); }
                }
            }
            if (hdrOk) for (uint16_t i = 0; i < 256; i++) {
                uint16_t idx = (uint16_t)(off + i);
                if (idx >= 2 && idx < span) sum = (uint16_t)(sum + page[i]);
                if (idx >= span) page[i] = 0;                        // original map files are zero-padded after the map span (sample maps)
            }
            if (hh == 0x9F && withId && blankPage(page)) {          // identification label in the unused tail (not part of the map span)
                memset(page, 0, 256);
                static const char lbl[] = "CSR Download";
                memcpy(page, lbl, sizeof(lbl));
                if (desc && desc[0]) strncpy((char *)page + sizeof(lbl), desc, 256 - sizeof(lbl) - 1);
            }
            if (sink && !sink(page, 256, ctx)) { clientOk = false; Serial.println("[ECM-MAP] client went away - finishing the ECM program anyway"); }
            else pagesSunk++;
        }
        if (hh == 0xFF) break;
        uint32_t el = millis() - t0;
        if (el < kPageMs) delay(kPageMs - el);
    }

    // end of program: 03 7F 00 00
    uint8_t end[8]; uint16_t el2 = 0;
    bool endOk = isoRecv(end, sizeof(end), el2, 2500) && el2 >= 3 && end[0] == 0x7F && end[1] == 0x00;
    Serial.printf("[ECM-MAP] end-of-program frame %s\n", endOk ? "received" : "NOT received");

    bool whole = !windowFail && clientOk && pagesSunk == 96;
    char msg[120];
    if (whole) {
        const bool csumOk = hdrOk && (uint16_t)(hdrWord + sum) == 0;     // header word = -(sum of bytes[2:span]) (section 8)
        snprintf(msg, sizeof(msg), "OK: 96 pages, ECU %u, map header %s", s_bkId.version,
                 !hdrOk ? "NOT found at 7F:4000 (blank/other ECM?)" : (csumOk ? "and checksum valid" : "found but CHECKSUM WRONG"));
    } else snprintf(msg, sizeof(msg), "INCOMPLETE: %u/96 pages%s", pagesSunk, windowFail ? " (ECM stopped answering)" : (clientOk ? "" : " (download aborted)"));
    s_env.end();
    stMsg(msg);
    portENTER_CRITICAL(&s_stMux); s_st.ok = whole; portEXIT_CRITICAL(&s_stMux);
    startFinish(s_bkId);
    return whole;
}

// ===============================================================================================================
// RESTORE
// ===============================================================================================================
struct RestoreArgs { uint8_t *img; uint16_t span; bool prelude; };

static bool fail(const char *m, uint8_t nrc = 0) {
    portENTER_CRITICAL(&s_stMux); s_st.nrc = nrc; portEXIT_CRITICAL(&s_stMux);
    stMsg(m);
    return false;
}

static bool restoreRun(const RestoreArgs &a, Ident &id) {
    char err[100] = ""; uint8_t nrc = 0; uint8_t rsp[24]; uint16_t rl = 0;
    stSet("session + identification", 2);
    if (!romIdentify(id, err, sizeof(err))) return fail(err);
    uint16_t mver = (uint16_t)((a.img[0x10] << 8) | a.img[0x11]);
    const bool imgOld = (((uint32_t)a.img[4] << 24 | (uint32_t)a.img[5] << 16 | (uint32_t)a.img[6] << 8 | a.img[7]) == 0x000F8000UL);
    if (imgOld != isOld(id.version)) return fail("map type does not match this ECM family (old-CAN / S12X)");
    if (mver != id.version) { snprintf(err, sizeof(err), "map version %u != ECU version %u (F1F5) - wrong map for this ECM", mver, id.version); return fail(err); }

    if (a.prelude) {                                                   // section 7.1 (tolerated: "may not be needed on a real ECM")
        stSet("flash preparation (prelude)", 5);
        uint8_t seed[8], sl = 0;
        for (int stage = 0; stage < 2; stage++) {
            sessionReq(0x03, nrc);
            bool got = romSeed(seed, sl, nrc);
            uint8_t tmp[16]; uint8_t tl = 0; readDid(0xF1F6, tmp, sizeof(tmp), tl);
            if (got) romKey(id, seed, sl, nrc);
            if (stage == 0) { const uint8_t r[4] = {0x2E, 0x01, 0x01, 0x00}; udsReq(r, 4, rsp, sizeof(rsp), rl, 1500, &nrc); }
            else            { const uint8_t r[4] = {0x2F, 0x05, 0x08, 0x80}; udsReq(r, 4, rsp, sizeof(rsp), rl, 1500, &nrc); }
        }
        uint8_t v[8]; memcpy(v, id.f1e8, 8); v[3] |= 0x02;
        if (sl) romKey(id, seed, sl, nrc);                              // key again, no new seed (an NRC is tolerated)
        writeF1E8(v, nrc);
    }

    stSet("programming sessions + security", 10);                       // section 7.2
    if (!sessionReq(0x03, nrc)) return fail("session 10 03 refused", nrc);
    { uint8_t s[8], l = 0; if (!romSeed(s, l, nrc)) return fail("27 01 refused", nrc); }
    if (!sessionReq(0x04, nrc)) return fail("session 10 04 refused", nrc);
    { uint8_t s[8], l = 0; if (!romSeed(s, l, nrc)) return fail("27 01 refused (04)", nrc); }
    if (!sessionReq(0x02, nrc)) return fail("programming session 10 02 refused", nrc);
    if (!romUnlock(id, err, sizeof(err))) return fail(err);

    if (isOld(id.version)) {                                            // ---- old HCS12 ECM (spec 10): write program, 36 blocks of 256 B ----
        stSet("downloading write program", 14);
        if (!stubDownload(id.version, STUB_2011_WRITE, err, sizeof(err))) return fail(err);
        uint8_t m3[11]; memcpy_P(m3, ECM_STUB_2011W_MAP, 11);
        if (udsReq(m3, 11, rsp, sizeof(rsp), rl, 2000, &nrc) != 1) return fail("old-CAN program refused the map RequestDownload", nrc);
        uint8_t *m = (uint8_t *)malloc(258);
        if (!m) return fail("no memory");
        uint8_t ss = 0; bool good = true;
        for (uint16_t off = 0; off < a.span && good; off = (uint16_t)(off + 256)) {   // the original tool sends 256-byte blocks (log, Softail 2011)
            ss++;
            const uint16_t n = (uint16_t)((a.span - off) < 256 ? (a.span - off) : 256);
            const bool last = (uint32_t)off + 256 >= a.span;
            stSet("writing blocks", 18 + (int)((uint32_t)off * 72 / a.span));
            m[0] = 0x36; m[1] = ss; memcpy(m + 2, a.img + off, n);
            flushQ();
            if (!isoSend(m, (uint16_t)(n + 2), 3)) { snprintf(err, sizeof(err), "block %u: no Flow Control - MAP PARTLY WRITTEN, repeat the restore", ss); good = false; }
            else if (!isoRecv(rsp, sizeof(rsp), rl, 10000)) { snprintf(err, sizeof(err), "block %u not acknowledged - MAP PARTLY WRITTEN, repeat the restore", ss); good = false; }
            else if (rl >= 3 && rsp[0] == 0x7F) { snprintf(err, sizeof(err), "block %u rejected (NRC 0x%02X)%s", ss, rsp[2], ss > 1 ? " - MAP PARTLY WRITTEN, repeat the restore" : ""); nrc = rsp[2]; good = false; }
            else if (rl != 3 || rsp[0] != 0x76 || rsp[1] != ss || rsp[2] != (last ? 0x86 : 0x00)) { snprintf(err, sizeof(err), "block %u: unexpected reply - MAP PARTLY WRITTEN, repeat the restore", ss); good = false; }
        }
        free(m);
        return good ? true : fail(err, nrc);
    }

    stSet("downloading flash program to the ECM", 14);
    if (!stubDownload(id.version, STUB_S12X, err, sizeof(err))) return fail(err);
    {   // The program takes the block count from the map header that is ALREADY in the ECM flash. If that span differs from the
        // image we are about to write, stop BEFORE the erase (page FF ends the program cleanly).
        uint8_t pg[256];
        if (readPage(0x40, pg) && pg[2] == 0 && pg[3] == 2) {
            uint32_t cs = ((uint32_t)pg[8] << 24 | (uint32_t)pg[9] << 16 | (uint32_t)pg[10] << 8 | pg[11]) - ((uint32_t)pg[4] << 24 | (uint32_t)pg[5] << 16 | (uint32_t)pg[6] << 8 | pg[7]) + 1;
            if (cs != a.span) {
                if (readPage(0xFF, pg)) { uint8_t e[8]; uint16_t el = 0; isoRecv(e, sizeof(e), el, 2500); }
                snprintf(err, sizeof(err), "map in the ECM has span 0x%04lX, the file 0x%04X - not the same map family, nothing was erased", (unsigned long)cs, a.span);
                return fail(err);
            }
        }
    }

    const uint8_t nn = (uint8_t)(a.span >> 8);                          // 0x28 or 0x40 blocks
    stSet("erasing the map", 18);
    const uint8_t er[7] = {0x34, 0x00, nn, 0x00, 0x7F, 0x40, 0x00};
    flushQ(); isoSend(er, 7, 0);
    if (!isoRecv(rsp, sizeof(rsp), rl, 5000)) return fail("erase: no reply from the ECM program");
    if (rl >= 3 && rsp[0] == 0x7F) return fail("erase refused by the ECM program (map header in the ECM not recognised)", rsp[2]);
    if (rl != 7 || rsp[0] != 0x74 || rsp[2] != nn) return fail("erase: unexpected reply");

    // From here on the map is gone: a failure leaves a half-written ECM - say so clearly.
    uint8_t msg258[258];
    for (uint8_t ss = 1; ss <= nn; ss++) {
        stSet("writing blocks", 20 + (int)(ss * 70 / nn));
        msg258[0] = 0x36; msg258[1] = ss;
        memcpy(msg258 + 2, a.img + (uint32_t)(ss - 1) * 256, 256);
        flushQ();
        if (!isoSend(msg258, 258, 3)) { snprintf(err, sizeof(err), "block %u: no Flow Control - MAP PARTLY WRITTEN, repeat the restore", ss); return fail(err); }
        if (!isoRecv(rsp, sizeof(rsp), rl, 3000)) { snprintf(err, sizeof(err), "block %u not acknowledged - MAP PARTLY WRITTEN, repeat the restore", ss); return fail(err); }
        if (rl >= 3 && rsp[0] == 0x7F) { snprintf(err, sizeof(err), "block %u rejected (NRC 0x%02X) - MAP PARTLY WRITTEN, repeat the restore", ss, rsp[2]); return fail(err, rsp[2]); }
        if (rl < 3 || rsp[0] != 0x76 || rsp[1] != ss) { snprintf(err, sizeof(err), "block %u: unexpected reply - MAP PARTLY WRITTEN, repeat the restore", ss); return fail(err); }
    }
    isoRecv(rsp, sizeof(rsp), rl, 3000);                                // 03 7F 00 00 normal end, the ECM resets
    return true;
}

static void restoreTask(void *arg) {
    RestoreArgs a = *(RestoreArgs *)arg;
    delete (RestoreArgs *)arg;
    Ident id; memset(&id, 0, sizeof(id));
    bool ok = false;
    if (!s_env.begin()) fail("UDS bus busy");
    else {
        ok = restoreRun(a, id);
        s_env.end();
    }
    free(a.img);
    if (ok) {
        stMsg("OK: map written. The ECM restarts - cycle the ignition and check the bike.");
        portENTER_CRITICAL(&s_stMux); s_st.ok = true; portEXIT_CRITICAL(&s_stMux);
        startFinish(id);
    } else {
        char m[120]; portENTER_CRITICAL(&s_stMux); strncpy(m, s_st.message, sizeof(m) - 1); m[sizeof(m) - 1] = 0; portEXIT_CRITICAL(&s_stMux);
        stSet("failed", -1);
        stEnd(false, m[0] ? m : "restore failed");
    }
    vTaskDelete(nullptr);
}

bool EcmFlash::restoreStart(uint8_t *img, uint16_t imgLen, bool prelude, bool force, char *msg, size_t msgLen) {
    (void)force;
    uint16_t span = 0, ver = 0;
    const char *bad = checkImage(img, imgLen, span, ver);
    if (bad[0]) { snprintf(msg, msgLen, "%s", bad); free(img); return false; }
    if (!stBegin("restore")) { snprintf(msg, msgLen, "an ECM map job is already running"); free(img); return false; }
    RestoreArgs *ra = new (std::nothrow) RestoreArgs{img, span, prelude};
    if (!ra || xTaskCreate(restoreTask, "ecmRst", 7168, ra, 4, nullptr) != pdPASS) {
        delete ra; free(img);
        stEnd(false, "no memory for the restore task");
        snprintf(msg, msgLen, "no memory for the restore task");
        return false;
    }
    stSet("starting", 1);
    return true;
}
