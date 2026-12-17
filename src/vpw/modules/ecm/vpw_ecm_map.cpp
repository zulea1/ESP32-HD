/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_ecm_map.cpp
 * @brief J1850 ECM map backup / restore job (task, status, file). See vpw_ecm_map.h.
 */
#include "vpw_ecm_map.h"
#include "vpw_ecm_map_core.h"
#include "vpw_ecm_algo.h"
#include "vpw_handler.h"
#include "vpw_phy.h"
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>
#include <ctype.h>
#include <new>

// ---------------------------------------------------------------------------------------------------------------
// Status
// ---------------------------------------------------------------------------------------------------------------
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static struct {
    bool     running, done, ok;
    char     op[8];
    char     phase[40];
    uint8_t  pct;
    char     message[120];
    char     vin[18], pn[13], cal[13];
    int16_t  ecuVersion;        // -1 unknown
    bool     imageOk;           // backup: header + checksum of the read image are valid
    uint16_t span;
} s_st;

static uint8_t *s_img = nullptr;        // backup result (8192 B) - kept until the next job
static bool     s_fileReady = false;

static void stPhase(const char *phase, int pct) {
    portENTER_CRITICAL(&s_mux);
    if (phase) { strncpy(s_st.phase, phase, sizeof(s_st.phase) - 1); s_st.phase[sizeof(s_st.phase) - 1] = 0; }
    if (pct >= 0) s_st.pct = (uint8_t)(pct > 100 ? 100 : pct);
    portEXIT_CRITICAL(&s_mux);
    if (phase) Serial.printf("[VPW-MAP] %s (%d%%)\n", phase, pct);
}
static bool stBegin(const char *op) {
    bool ok = false;
    portENTER_CRITICAL(&s_mux);
    if (!s_st.running) {
        memset(&s_st, 0, sizeof(s_st));
        s_st.running = true; s_st.ecuVersion = -1;
        strncpy(s_st.op, op, sizeof(s_st.op) - 1);
        ok = true;
    }
    portEXIT_CRITICAL(&s_mux);
    return ok;
}
static void stEnd(bool ok, const char *msg) {
    portENTER_CRITICAL(&s_mux);
    s_st.ok = ok; s_st.done = true; s_st.running = false; s_st.pct = ok ? 100 : s_st.pct;
    strncpy(s_st.message, msg ? msg : "", sizeof(s_st.message) - 1); s_st.message[sizeof(s_st.message) - 1] = 0;
    portEXIT_CRITICAL(&s_mux);
    Serial.printf("[VPW-MAP] END ok=%d: %s\n", ok, msg ? msg : "");
}
static void stIdent(const VpwMapIdent &id) {
    portENTER_CRITICAL(&s_mux);
    memcpy(s_st.vin, id.vin, sizeof(s_st.vin)); memcpy(s_st.pn, id.pn, sizeof(s_st.pn)); memcpy(s_st.cal, id.cal, sizeof(s_st.cal));
    s_st.ecuVersion = id.haveVersion ? id.ecuVersion : -1;
    portEXIT_CRITICAL(&s_mux);
}

bool VpwEcmMap::isRunning() { return s_st.running; }
bool VpwEcmMap::fileReady() { return s_fileReady && s_img != nullptr && !s_st.running; }

static void jsonSafe(char *s) { for (; *s; s++) if (*s == '"' || *s == '\\' || (uint8_t)*s < 0x20) *s = ' '; }

void VpwEcmMap::statusJson(char *buf, size_t n) {
    decltype(s_st) c;
    portENTER_CRITICAL(&s_mux);
    memcpy(&c, &s_st, sizeof(c));
    portEXIT_CRITICAL(&s_mux);
    jsonSafe(c.message); jsonSafe(c.phase); jsonSafe(c.vin); jsonSafe(c.pn); jsonSafe(c.cal);
    snprintf(buf, n, "{\"ok\":%s,\"running\":%s,\"done\":%s,\"op\":\"%s\",\"phase\":\"%s\",\"pct\":%u,\"message\":\"%s\","
                     "\"vin\":\"%s\",\"pn\":\"%s\",\"cal\":\"%s\",\"ecu_version\":%d,\"image_ok\":%s,\"span\":%u,\"file\":%s}",
             c.ok ? "true" : "false", c.running ? "true" : "false", c.done ? "true" : "false", c.op, c.phase, c.pct, c.message,
             c.vin, c.pn, c.cal, (int)c.ecuVersion, c.imageOk ? "true" : "false", (unsigned)c.span,
             fileReady() ? "true" : "false");
}

// ---------------------------------------------------------------------------------------------------------------
// Bus I/O for the protocol engine
// ---------------------------------------------------------------------------------------------------------------
static bool ioTx(void *, const uint8_t *f, uint16_t n) { return VpwPhy::sendLong(f, n); }
static int  ioRx(void *, uint8_t *f, uint16_t max, uint32_t ms) { return VpwPhy::recvLong(f, max, ms); }
static uint32_t ioMs(void *) { return millis(); }
static void ioProg(void *, const char *ph, int pct) { stPhase(ph, pct); }
static bool ioKey(void *, uint8_t table, const uint8_t seed[2], uint8_t key[2]) {
    uint8_t kl = 0;
    return vpwEcmComputeSecurityKeyTable(table, 0x00, seed, 2, key, &kl) && kl == 2;
}
static const VpwMapIo kIo = { ioTx, ioRx, ioMs, ioProg, ioKey, nullptr };

// ---------------------------------------------------------------------------------------------------------------
// Job
// ---------------------------------------------------------------------------------------------------------------
struct Job { bool restore; bool verify; uint8_t *img; uint16_t span; uint8_t version; };

static void jobRun(Job &j) {
    char err[120] = {0};
    if (!VpwHandler::busLock(5000)) { stEnd(false, "VPW bus busy - try again"); return; }
    if (!VpwPhy::longRxBegin()) { VpwHandler::busUnlock(); stEnd(false, "long-frame receiver could not start (MCPWM/memory)"); return; }

    VpwMapIdent id; bool kernel = false;
    bool ok = vpwMapConnect(kIo, id, j.restore ? (int)j.version : -1, kernel, err, sizeof(err));
    stIdent(id);
    if (ok && !j.restore) {
        ok = vpwMapRead(kIo, j.img, err, sizeof(err));
    } else if (ok && j.restore) {
        ok = vpwMapWrite(kIo, j.img, vpwMapBlocksFor(j.version), err, sizeof(err));
        if (ok && j.verify) {
            stPhase("Verifying (reading back)", 90);
            uint8_t *rb = (uint8_t *)malloc(VPW_MAP_IMG_MAX);
            if (!rb) { ok = false; snprintf(err, sizeof(err), "written, but no memory to verify"); }
            else {
                if (!vpwMapRead(kIo, rb, err, sizeof(err))) ok = false;
                else if (memcmp(rb, j.img, j.span) != 0) { ok = false; snprintf(err, sizeof(err), "written, but the read-back differs from the file"); }
                free(rb);
            }
        }
    }
    if (kernel) { stPhase("Leaving the kernel (35 52, 20)", -1); vpwMapExit(kIo); delay(50); }
    VpwPhy::longRxEnd();
    VpwHandler::busUnlock();

    if (!ok) { stEnd(false, err[0] ? err : "failed"); return; }
    if (!j.restore) {
        uint16_t span = 0; uint8_t ver = 0;
        const char *why = vpwMapCheckImage(j.img, VPW_MAP_IMG_MAX, span, ver);
        portENTER_CRITICAL(&s_mux);
        s_st.imageOk = (why[0] == 0); s_st.span = span;
        portEXIT_CRITICAL(&s_mux);
        s_fileReady = true;
        char m[120];
        if (why[0] == 0) snprintf(m, sizeof(m), "Backup OK: EcuVersion %02X, %u bytes, checksum OK.", ver, (unsigned)span);
        else             snprintf(m, sizeof(m), "Read done, but the image is not valid (%s). Raw 8 KB kept in the file.", why);
        stEnd(why[0] == 0, m);
    } else {
        char m[120];
        snprintf(m, sizeof(m), "Restore OK: %u blocks written%s.", (unsigned)vpwMapBlocksFor(j.version), j.verify ? " and verified" : "");
        stEnd(true, m);
    }
}

static void jobTask(void *arg) {
    Job *j = (Job *)arg;
    jobRun(*j);
    if (j->restore) free(j->img);       // a backup's buffer stays (s_img) for the download
    delete j;
    vTaskDelete(nullptr);
}

static bool spawn(Job *j, char *msg, size_t n) {
    if (xTaskCreate(jobTask, "vpwMap", 6144, j, 4, nullptr) != pdPASS) {
        snprintf(msg, n, "could not start the task (memory)");
        return false;
    }
    return true;
}

bool VpwEcmMap::startBackup(char *msg, size_t n) {
    if (!VpwHandler::isReady()) { snprintf(msg, n, "J1850 PHY not ready"); return false; }
    if (heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL) < 16384 + 4096) {
        snprintf(msg, n, "not enough free memory for the edge buffer"); return false;
    }
    if (!stBegin("backup")) { snprintf(msg, n, "a J1850 map job is already running"); return false; }
    s_fileReady = false;
    if (!s_img) s_img = (uint8_t *)malloc(VPW_MAP_IMG_MAX);
    if (!s_img) { stEnd(false, "no memory"); snprintf(msg, n, "no memory"); return false; }
    memset(s_img, 0, VPW_MAP_IMG_MAX);
    Job *j = new (std::nothrow) Job{ false, false, s_img, VPW_MAP_IMG_MAX, 0 };
    if (!j || !spawn(j, msg, n)) { delete j; stEnd(false, "could not start"); if (!msg[0]) snprintf(msg, n, "no memory"); return false; }
    return true;
}

bool VpwEcmMap::startRestore(uint8_t *img, uint32_t imgLen, bool verify, char *msg, size_t n) {
    uint16_t span = 0; uint8_t ver = 0;
    const char *why = vpwMapCheckImage(img, imgLen, span, ver);
    if (why[0]) { free(img); snprintf(msg, n, "%s", why); return false; }
    const uint8_t blocks = vpwMapBlocksFor(ver);
    if ((uint32_t)span > (uint32_t)blocks * VPW_MAP_BLOCK) {
        free(img); snprintf(msg, n, "map is %u bytes but the original tool writes only %u blocks for EcuVersion %02X", (unsigned)span, (unsigned)blocks, ver);
        return false;
    }
    if (!VpwHandler::isReady()) { free(img); snprintf(msg, n, "J1850 PHY not ready"); return false; }
    if (heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL) < 16384 + 4096 + (verify ? VPW_MAP_IMG_MAX : 0)) {
        free(img); snprintf(msg, n, "not enough free memory"); return false;
    }
    if (!stBegin("restore")) { free(img); snprintf(msg, n, "a J1850 map job is already running"); return false; }
    // bytes past the image span are sent as zeros (the original map files are zero there)
    if (imgLen < VPW_MAP_IMG_MAX) memset(img + imgLen, 0, VPW_MAP_IMG_MAX - imgLen);
    Job *j = new (std::nothrow) Job{ true, verify, img, span, ver };
    if (!j) { free(img); stEnd(false, "no memory"); snprintf(msg, n, "no memory"); return false; }
    if (!spawn(j, msg, n)) { free(img); delete j; stEnd(false, "could not start"); return false; }
    return true;
}

bool VpwEcmMap::streamFile(VpwMapSink sink, void *ctx) {
    if (!fileReady()) return false;
    const uint16_t span = s_st.imageOk ? s_st.span : VPW_MAP_IMG_MAX;    // invalid image: give the raw 8 KB
    uint32_t sent = 0;
    while (sent < span) {
        uint16_t k = (uint16_t)((span - sent) > 1024 ? 1024 : (span - sent));
        if (!sink(s_img + sent, k, ctx)) return false;
        sent += k;
    }
    static const uint8_t zeros[512] = {0};
    while (sent < VPW_MAP_FILE_BYTES) {
        uint16_t k = (uint16_t)((VPW_MAP_FILE_BYTES - sent) > sizeof(zeros) ? sizeof(zeros) : (VPW_MAP_FILE_BYTES - sent));
        if (!sink(zeros, k, ctx)) return false;
        sent += k;
    }
    return true;
}

void VpwEcmMap::fileName(char *out, size_t n) {
    char cal[13]; char vin[18];
    portENTER_CRITICAL(&s_mux);
    memcpy(cal, s_st.cal, sizeof(cal)); memcpy(vin, s_st.vin, sizeof(vin));
    portEXIT_CRITICAL(&s_mux);
    for (char *p = cal; *p; p++) if (!isalnum((unsigned char)*p)) *p = '_';
    size_t vl = strlen(vin);
    snprintf(out, n, "ecm_j1850_%s_%s.bin", cal[0] ? cal : "map", vl >= 6 ? vin + vl - 6 : "noVIN");
}
