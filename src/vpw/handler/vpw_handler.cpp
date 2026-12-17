/**
 * vpw_handler.cpp - see vpw_handler.h for the protocol overview and the UdsHandler-mirroring
 * rationale. Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>.
 * SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 *
 * Fully independent of the CAN/UDS side of this project (src/can/, src/common/uds_handler.*,
 * src/common/can_driver.*) - this file never includes, and is never included by, any of those.
 */
#include "vpw_handler.h"
#include "vpw_phy.h"
#include "vpw_model.h"
#include "vpw_idle.h"
#include "vpw_abs_algo.h"
#include "vpw_ecm_algo.h"
#include "vpw_tssm_algo.h"
#include <string.h>
#include <strings.h>   // strcasecmp (live-ENUM name cross-reference, case-insensitive)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#define VPW_TESTER_ADDR   0xF1
#define VPW_PRIORITY      0x0C
#define VPW_KEY_ACCEPT    0x34
#define VPW_KEY_REJECT    0x35
#define VPW_MAX_PAYLOAD   10    // VpwPhy::send()'s VPW_MAX_BYTES(16) - 3(header) - 1(mode) - 1(spare)

static bool s_ready = false;

bool VpwHandler::begin(uint8_t txPin, uint8_t rxPin) {
    s_ready = VpwPhy::begin(txPin, rxPin);
    return s_ready;
}
void VpwHandler::end() { VpwPhy::end(); s_ready = false; }
bool VpwHandler::isReady() { return s_ready; }

uint8_t VpwHandler::moduleCount() { return VPW_MODULE_COUNT; }
const VpwModuleDef& VpwHandler::moduleDefByIndex(uint8_t idx) {
    static const VpwModuleDef dummy = {"?", 0xFF, 0x00, 0, 0, nullptr, 0, nullptr, 0, nullptr, 0, nullptr, 0, ""};
    if (idx >= VPW_MODULE_COUNT) return dummy;
    return VPW_MODULES[idx];
}
int8_t VpwHandler::moduleIndexForAddr(uint8_t addr) {
    uint8_t idx = vpwModuleByAddr(addr);
    return (idx == 0xFF) ? -1 : (int8_t)idx;
}
bool VpwHandler::moduleCapsForAddr(uint8_t addr, VpwModuleCaps& caps) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) { caps = {false, false, false, false}; return false; }
    const VpwModuleDef& M = VPW_MODULES[idx];
    caps.dtc = true;                 // every cataloged VPW module supports mode 0x19/0x14
    caps.inputs = M.ds_count > 0;
    caps.outputs = M.act_count > 0;
    caps.special = M.spe_count > 0;
    return true;
}

uint32_t VpwHandler::txFrames()    { return VpwPhy::txFrames(); }
uint32_t VpwHandler::rxFrames()    { return VpwPhy::rxFrames(); }
uint32_t VpwHandler::rxCrcErrors() { return VpwPhy::rxCrcErrors(); }

// Every vpwExchange() call - whatever triggered it (an actuator command, a telemetry poll, a DTC
// read, a special-function read/write, SecurityAccess, ...) - goes through this single mutex, taken
// with an unbounded wait (portMAX_DELAY) and released only after that exchange's response or its
// final timeout. This makes one full send+wait-for-response-or-timeout cycle strictly atomic on the
// bus: whichever caller gets here first runs to completion before any other caller's frame can go
// out, so two commands can never interleave or collide on the single half-duplex wire. Today
// WebServer::handleClient() already processes one HTTP request at a time on a single task, so this
// mutex is never actually contended - it is a hard guarantee (not just "shouldn't currently race")
// against the bus-contention class of bug (a background telemetry poll's frame landing mid-exchange
// of a user-initiated command, which was observed to stall the Web UI for 10-20+ seconds), and it
// stays correct even if a future change ever calls into VPW from a second task.
static SemaphoreHandle_t s_vpwBusMutex = nullptr;

// Timestamp (millis) of the last VPW bus transaction. Updated on every vpwExchange so any real
// operation (read/write/unlock/actuator) resets the idle timer; the session keep-alive below only
// fires after >= VPW_KEEPALIVE_MS of bus silence, so it never collides with an in-progress sequence.
static uint32_t s_vpwLastActivityMs = 0;

// Long-job reservation (VpwHandler::busLock): the holder task keeps s_vpwBusMutex for the whole job.
static volatile TaskHandle_t s_vpwJobOwner = nullptr;
static inline bool vpwBlockedByJob() { return s_vpwJobOwner != nullptr && s_vpwJobOwner != xTaskGetCurrentTaskHandle(); }
#define VPW_KEEPALIVE_MS 1000u   // OBDSTAR KEEPTIME = 1000: resend LINKCMD (3C01) every 1 s when idle

// One request/response exchange: builds [0x0C, ecuAddr, 0xF1, mode, payload...], sends it, and
// waits (with a couple of retries) for a frame whose header is [0x0C, 0xF1, ecuAddr] and whose
// mode byte matches `mode | 0x40` (the VPW_RESP_FLAG convention). VPW is a single shared wire, so
// a stray/foreign frame during the wait window is just ignored and the wait continues.
static bool vpwExchangeLocked(uint8_t ecuAddr, uint8_t mode, const uint8_t* payload, uint8_t payloadLen,
                               uint8_t* respBuf, uint8_t respBufMax, uint8_t& respLen,
                               uint32_t timeoutMs, uint8_t retries, uint8_t priority = VPW_PRIORITY) {
    if (!s_ready) return false;
    if (payloadLen > VPW_MAX_PAYLOAD) payloadLen = VPW_MAX_PAYLOAD;

    uint8_t frame[4 + VPW_MAX_PAYLOAD];
    frame[0] = priority;        // 0x0C for everything except the few OBDSTAR frames sent with 0x6C
    frame[1] = ecuAddr;
    frame[2] = VPW_TESTER_ADDR;
    frame[3] = mode;
    if (payload && payloadLen) memcpy(frame + 4, payload, payloadLen);
    uint8_t flen = (uint8_t)(4 + payloadLen);

    const uint8_t wantMode = (uint8_t)(mode | VPW_RESP_FLAG);

    for (uint8_t attempt = 0; attempt <= retries; attempt++) {
        if (!VpwPhy::send(frame, flen)) continue;

        uint32_t deadline = millis() + timeoutMs;
        for (;;) {
            uint32_t left = deadline - millis();
            if ((int32_t)left <= 0) break;
            uint8_t in[16];
            int n = VpwPhy::recv(in, sizeof(in), left > 80 ? 80 : left);
            if (n < 0) { if (n == -3) { delay(5); } continue; }   // timeout slice or arm error: keep waiting
            if (n < 4) continue;                                  // too short to be header+mode
            if ((in[0] != VPW_PRIORITY && in[0] != priority) || in[1] != VPW_TESTER_ADDR || in[2] != ecuAddr) continue; // not for us
            if (in[3] != wantMode) continue;                       // not the response we're waiting for
            uint8_t dlen = (uint8_t)(n - 4);
            if (dlen > respBufMax) dlen = respBufMax;
            if (respBuf && dlen) memcpy(respBuf, in + 4, dlen);
            respLen = dlen;
            return true;
        }
    }
    return false;
}

// Public entry point: takes s_vpwBusMutex (creating it lazily on first use - safe here since
// VpwHandler::begin() runs single-threaded at boot, before any task can call this), runs exactly
// one send+wait-for-response-or-timeout cycle via vpwExchangeLocked(), then releases the mutex. See
// s_vpwBusMutex's comment above for why this must be a single, non-reentrant critical section.
static bool vpwExchange(uint8_t ecuAddr, uint8_t mode, const uint8_t* payload, uint8_t payloadLen,
                         uint8_t* respBuf, uint8_t respBufMax, uint8_t& respLen,
                         uint32_t timeoutMs = 150, uint8_t retries = 2) {
    if (vpwBlockedByJob()) return false;          // an ECM map job owns the bus
    if (!s_vpwBusMutex) s_vpwBusMutex = xSemaphoreCreateMutex();
    if (s_vpwBusMutex && xSemaphoreTake(s_vpwBusMutex, portMAX_DELAY) != pdTRUE) return false;
    bool ok = vpwExchangeLocked(ecuAddr, mode, payload, payloadLen, respBuf, respBufMax, respLen, timeoutMs, retries);
    s_vpwLastActivityMs = millis();   // mark bus activity (resets the keep-alive idle timer)
    if (s_vpwBusMutex) xSemaphoreGive(s_vpwBusMutex);
    return ok;
}

// Session keep-alive: OBDSTAR holds a VPW module's session open by resending LINKCMD=3C01 every
// KEEPTIME (1000 ms). Called from the web server loop while a VPW module is selected; only sends
// when the bus has been idle >= VPW_KEEPALIVE_MS, so real operations (which keep the bus busy)
// suppress it and it never interrupts a multi-frame sequence. Fire-and-forget: the 3C01 reply is
// ignored - the point is just the transaction. addr is the module's 1-byte J1850 address.
void VpwHandler::sessionKeepAlive(uint8_t addr) {
    if (!s_ready || moduleIndexForAddr(addr) < 0) return;
    if (s_vpwJobOwner != nullptr) { s_vpwLastActivityMs = millis(); return; }   // map job running: it keeps the ECM busy
    if ((uint32_t)(millis() - s_vpwLastActivityMs) < VPW_KEEPALIVE_MS) return;
    uint8_t pid = 0x01; uint8_t resp[12]; uint8_t rlen = 0;
    vpwExchange(addr, VPW_MODE_READID, &pid, 1, resp, sizeof(resp), rlen, 120, 0);   // 3C 01
}

// Read the vehicle VIN from the EFI/ECM (0x10). On J1850-VPW the VIN is NOT a standalone/global node
// and most modules (ABS, TSSM, SPEEDO, INS, SPDM) have no VIN field of their own - but the ECM is
// always present and always holds it (3C0F/3C10/3C11, mirrored in the Radio). So the Vehicle block on
// a VIN-less module is sourced by reading the ECM directly here. Reuses readInfoVpw's exact ASCII
// concatenation/trim so the VIN matches what the ECM's own "Read ECU Information" shows. Returns true
// and fills out (<=17 chars + NUL) on success.
bool VpwHandler::readGlobalVin(char* out, size_t outLen) {
    if (!out || outLen < 2) return false;
    out[0] = '\0';
    VpwInfoValue items[8];
    uint8_t n = readInfoVpw(0x10, items, 8);   // ECM (EFI) - always present
    for (uint8_t i = 0; i < n; i++) {
        if (strstr(items[i].name, "VIN") && items[i].ok && strlen(items[i].text) >= 11) {
            strncpy(out, items[i].text, outLen - 1); out[outLen - 1] = '\0';
            return true;
        }
    }
    return false;
}

bool VpwHandler::vpwInit(uint8_t addr, uint32_t timeoutMs) {
    uint8_t resp[8]; uint8_t rlen = 0;
    return vpwExchange(addr, VPW_MODE_INIT, nullptr, 0, resp, sizeof(resp), rlen, timeoutMs, 1);
}

// --- VPW profile auto-detection ---------------------------------------------------------------
// Mirrors the emulator's own basis for serving per-profile data (see vpw_sim.cpp's 0x3C06 ECM
// handler comment and vpw_tssm_catalog.h's profile-table comment): a real tester never asks the
// user which profile to use, it reads an identity "key" off the ECU and picks the matching
// catalog entry itself. Detected once per address and cached; cleared on every module scan.
static int8_t s_detectedProfile[VPW_MODULE_COUNT];
static bool   s_profileCacheInit = false;
static void vpwResetProfileCache() {
    for (uint8_t i = 0; i < VPW_MODULE_COUNT; i++) s_detectedProfile[i] = -1;
    s_profileCacheInit = true;
}

// ECM: 3C06 -> 7C 06 <up to 4 sig bytes>. Hex-encode (upper-case, no spaces - matches OBDSTAR's
// CDataConvert::BinaryToString "%02X") and prefix-match against each profile's `sig` field. A
// profile whose sig isn't valid hex (profile 0's "DEFAULT") can never match an encoded-hex string,
// so it is naturally the fallback when no other profile's signature matches - exactly like the
// emulator's own "a non-hex sig emits 00s and falls through to the DEFAULT profile" behavior.
static uint8_t vpwDetectEcmProfile(uint8_t ecuAddr) {
    uint8_t resp[8]; uint8_t rlen = 0;
    uint8_t pid = 0x06;
    if (!vpwExchange(ecuAddr, VPW_MODE_READID, &pid, 1, resp, sizeof(resp), rlen, 250) || rlen < 2) return 0;
    // resp = [pid, sigBytes...] (0x3C echoes the pid)
    uint8_t sigLen = (uint8_t)(rlen - 1);
    if (sigLen > 4) sigLen = 4;
    static const char* hx = "0123456789ABCDEF";
    char code[9]; uint8_t cn = 0;
    for (uint8_t i = 0; i < sigLen; i++) {
        code[cn++] = hx[(resp[1 + i] >> 4) & 0xF];
        code[cn++] = hx[resp[1 + i] & 0xF];
    }
    code[cn] = '\0';

    for (uint8_t p = 0; p < VPW_ECM_PROFILE_COUNT; p++) {
        const char* sig = VPW_ECM_PROFILES[p].sig;
        size_t slen = strlen(sig);
        if (slen == 0 || slen > cn) continue;
        if (strncmp(code, sig, slen) == 0) return p;
    }
    return 0;   // no signature matched -> Dyna/base (DEFAULT) profile
}

// TSSM: read Parts Number (3C01 then 3C02, concatenated - same chunked-ASCII convention
// readInfoVpw() uses for a module's other multi-pid identity fields) and match it against each
// profile's part_number string ("OBDSTAR shows the menu that matches the reported Parts Number").
static uint8_t vpwDetectTssmProfile(uint8_t ecuAddr) {
    char pn[16]; uint8_t pnLen = 0;
    const uint8_t pids[2] = { 0x01, 0x02 };
    for (uint8_t c = 0; c < 2; c++) {
        uint8_t resp[8]; uint8_t rlen = 0;
        if (!vpwExchange(ecuAddr, VPW_MODE_READID, &pids[c], 1, resp, sizeof(resp), rlen, 250) || rlen < 2) continue;
        for (uint8_t z = 1; z < rlen && pnLen < sizeof(pn) - 1; z++) {
            uint8_t b = resp[z];
            pn[pnLen++] = (b >= 0x20 && b < 0x7F) ? (char)b : '.';
        }
    }
    pn[pnLen] = '\0';
    if (pnLen == 0) return 0;

    for (uint8_t p = 0; p < VPW_TSSM_PROFILE_COUNT; p++) {
        size_t plen = strlen(VPW_TSSM_PROFILES[p].part_number);
        if (plen > 0 && plen <= pnLen && strncmp(pn, VPW_TSSM_PROFILES[p].part_number, plen) == 0) return p;
    }
    return 0;   // unrecognized part number -> base (68920-01, 4 act / 6 func) profile
}

uint8_t VpwHandler::activeProfileForAddr(uint8_t addr) {
    if (!s_profileCacheInit) vpwResetProfileCache();
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return 0;
    const VpwModuleDef& M = VPW_MODULES[idx];
    if (M.emu_idx != EMU_ECM && M.emu_idx != EMU_BCM) return 0;   // every other module has one profile
    if (s_detectedProfile[idx] >= 0) return (uint8_t)s_detectedProfile[idx];
    uint8_t p = (M.emu_idx == EMU_ECM) ? vpwDetectEcmProfile(M.ecu_addr) : vpwDetectTssmProfile(M.ecu_addr);
    s_detectedProfile[idx] = (int8_t)p;
    return p;
}

bool VpwHandler::searchModulesVpw(uint8_t* foundAddrs, uint8_t maxCount, uint8_t& foundCount, uint32_t timeoutMs) {
    foundCount = 0;
    if (!s_ready) return false;
    vpwResetProfileCache();   // re-detect fresh on every scan - may be a different bike now
    for (uint8_t i = 0; i < VPW_MODULE_COUNT && foundCount < maxCount; i++) {
        if (vpwInit(VPW_MODULES[i].ecu_addr, timeoutMs)) {
            foundAddrs[foundCount++] = VPW_MODULES[i].ecu_addr;
        }
    }
    return true;
}

// Case-insensitive exact-match helper (standalone, like this file's hexVal) - used only to cross-
// reference a VpwInfoItem against the VpwSpeDef of the same name when the two catalogs' labels
// differ only in capitalization (e.g. historically "Radio region code" vs "Radio Region Code").
static bool vpwNameEq(const char* a, const char* b) {
    while (*a && *b) {
        char ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca = (char)(ca - 'A' + 'a');
        if (cb >= 'A' && cb <= 'Z') cb = (char)(cb - 'A' + 'a');
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == *b;
}

uint8_t VpwHandler::readInfoVpw(uint8_t addr, VpwInfoValue* out, uint8_t maxItems) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0 || !out || maxItems == 0) return 0;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t n = 0;
    int lastSlot = -1;   // index in out[] of the previous item, for same-name concatenation

    // This module's special-function set (profile-independent for every module that has an INFO
    // enum cross-reference need - RADIO has exactly one profile) - used below to decode an INFO
    // item that is really a raw enum/bitfield byte (OBDSTAR looks it up in a SpcChangeText list)
    // rather than ASCII, by finding the special function of the same name and reusing its options.
    uint8_t speN = 0;
    const VpwSpeDef* spe = vpwSpeFor(M.emu_idx, 0, speN);

    for (uint8_t i = 0; i < M.info_count && n < maxItems; i++) {
        const VpwInfoItem& it = M.info[i];
        uint8_t resp[12]; uint8_t rlen = 0;
        bool ok;
        if (it.mode == VPW_MODE_READLIVE) {
            // Numeric info item (e.g. Speedo's Odometer, Radio's Trip Count) - OBDSTAR reads these
            // through the SAME live-data-style request a DS item uses (2A 01 <pid>), not the 3C
            // ASCII block; resp[0] echoes the 0x01, data starts at resp[1] (see readLiveVpw).
            uint8_t pl[2] = { 0x01, it.pid };
            ok = vpwExchange(M.ecu_addr, VPW_MODE_READLIVE, pl, 2, resp, sizeof(resp), rlen);
        } else {
            // Same "3C01" priming read readSpecialVpw's block path needs (see its comment) - an INFO
            // item that mirrors an enum/toggle special function (Radio's Region/Speaker/Intercom) is
            // read from the exact same pid/byte that function's own block read is, so it has the
            // exact same "reads back all-zero without a priming 3C01 first" issue. Only primes when
            // this item actually has such a match, so plain ASCII items (Part Number, VIN, ...) keep
            // their one-exchange read.
            bool needsPrime = false;
            for (uint8_t s = 0; s < speN && !needsPrime; s++) {
                if (spe[s].nopt > 0 && spe[s].cmd_pid == it.pid && vpwNameEq(spe[s].name, it.name)) needsPrime = true;
            }
            if (needsPrime) {
                uint8_t pid01 = 0x01; uint8_t pResp[12]; uint8_t pLen = 0;
                vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid01, 1, pResp, sizeof(pResp), pLen, 150, 0);
            }
            ok = vpwExchange(M.ecu_addr, it.mode, &it.pid, 1, resp, sizeof(resp), rlen);
        }

        char text[32]; uint8_t tlen = 0;
        if (ok && it.mode == VPW_MODE_READLIVE && it.src == (uint8_t)'N') {
            // Big-endian nbytes-wide raw value * scale (e.g. odometer ticks -> km).
            uint32_t raw = 0;
            uint8_t have = (rlen > 1) ? (uint8_t)(rlen - 1) : 0;
            uint8_t want = it.nbytes ? it.nbytes : 1;
            if (have > want) have = want;
            for (uint8_t z = 0; z < have; z++) raw = (raw << 8) | resp[1 + z];
            float val = (float)raw * it.scale;
            tlen = (uint8_t)snprintf(text, sizeof(text), (it.scale != 0.0f && it.scale < 1.0f) ? "%.1f" : "%.0f", val);
        } else if (ok && it.mode == VPW_MODE_READID && spe && rlen >= 2) {
            // Enum/bitfield info byte that mirrors a special function of the same name (e.g. Radio's
            // Region/Speaker Configuration/Intercom) - decode via that function's own option list
            // instead of showing the raw byte as (mostly unprintable) ASCII.
            const VpwSpeDef* match = nullptr;
            for (uint8_t s = 0; s < speN; s++) {
                if (spe[s].nopt > 0 && spe[s].cmd_pid == it.pid && vpwNameEq(spe[s].name, it.name)) { match = &spe[s]; break; }
            }
            if (match) {
                uint8_t bidx = (match->spc_pos != 0xFF) ? vpwBlockIndex(match->spc_pos) : 0;
                if ((uint8_t)(bidx + 1) < rlen) {
                    uint8_t raw = resp[1 + bidx];
                    if (match->wmask) raw &= match->wmask;
                    for (uint8_t o = 0; o < match->nopt; o++) {
                        if (match->opts[o].val == raw) { tlen = (uint8_t)snprintf(text, sizeof(text), "%s", match->opts[o].text); break; }
                    }
                }
            }
        }
        // Fallback: resp = [pid, data...] (0x3C echoes the pid); data bytes are ASCII for
        // VIN/Part/Calib/Serial - also what every item above falls back to if its own decode above
        // didn't run or didn't find a match, so nothing is ever silently left blank.
        if (tlen == 0 && ok && rlen >= 1) {
            // The ECU null-pads a VIN/Part/Calibration block out to the pid's fixed block length -
            // trim that trailing 0x00 (and 0xFF, seen on some blank/unprogrammed blocks) padding
            // BEFORE converting to text, instead of rendering each pad byte as a literal '.'
            // ("32416-01...." instead of "32416-01"). Only trailing padding is trimmed; any real
            // non-printable byte in the middle of the string still becomes '.' as before.
            uint8_t dlen = (uint8_t)(rlen - 1);
            while (dlen > 0 && (resp[dlen] == 0x00 || resp[dlen] == 0xFF)) dlen--;
            for (uint8_t z = 1; z <= dlen && tlen < sizeof(text) - 1; z++) {
                uint8_t b = resp[z];
                text[tlen++] = (b >= 0x20 && b < 0x7F) ? (char)b : '.';
            }
        }
        text[tlen] = '\0';

        if (lastSlot >= 0 && strcmp(out[lastSlot].name, it.name) == 0) {
            // Same field continued in a later PID (e.g. "Parts Number" split 0x01+0x02): append.
            strncat(out[lastSlot].text, text, sizeof(out[lastSlot].text) - strlen(out[lastSlot].text) - 1);
            if (ok) out[lastSlot].ok = true;
            continue;
        }

        out[n].name = it.name;
        strncpy(out[n].text, text, sizeof(out[n].text) - 1);
        out[n].text[sizeof(out[n].text) - 1] = '\0';
        out[n].ok = ok;
        lastSlot = n;
        n++;
    }
    return n;
}

int16_t VpwHandler::readDtcVpw(uint8_t addr, uint8_t out[][2], uint8_t maxCodes) {
    if (moduleIndexForAddr(addr) < 0) return -1;
    uint8_t sub = 0x02;
    uint8_t resp[14]; uint8_t rlen = 0;
    if (!vpwExchange(addr, 0x19, &sub, 1, resp, sizeof(resp), rlen, 250)) return -1;
    if (rlen < 1) return 0;
    // resp = [sub, (b0,b1)*n]
    uint8_t n = (uint8_t)((rlen - 1) / 2);
    if (n > maxCodes) n = maxCodes;
    for (uint8_t i = 0; i < n; i++) { out[i][0] = resp[1 + i * 2]; out[i][1] = resp[2 + i * 2]; }
    return (int16_t)n;
}

bool VpwHandler::clearDtcVpw(uint8_t addr) {
    if (moduleIndexForAddr(addr) < 0) return false;
    uint8_t resp[4]; uint8_t rlen = 0;
    return vpwExchange(addr, 0x14, nullptr, 0, resp, sizeof(resp), rlen, 250);
}

uint8_t VpwHandler::profileCountForAddr(uint8_t addr) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return 1;
    return vpwProfileCountFor(VPW_MODULES[idx].emu_idx);
}
uint8_t VpwHandler::actuatorCount(uint8_t addr, uint8_t profile) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return 0;
    uint8_t n = 0;
    vpwActFor(VPW_MODULES[idx].emu_idx, profile, n);
    return n;
}
const VpwActDef* VpwHandler::actuatorDef(uint8_t addr, uint8_t profile, uint8_t idxWanted) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return nullptr;
    uint8_t n = 0;
    const VpwActDef* act = vpwActFor(VPW_MODULES[idx].emu_idx, profile, n);
    if (!act || idxWanted >= n) return nullptr;
    return &act[idxWanted];
}
uint8_t VpwHandler::specialCount(uint8_t addr, uint8_t profile) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return 0;
    uint8_t n = 0;
    vpwSpeFor(VPW_MODULES[idx].emu_idx, profile, n);
    return n;
}
const VpwSpeDef* VpwHandler::specialDef(uint8_t addr, uint8_t profile, uint8_t idxWanted) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return nullptr;
    uint8_t n = 0;
    const VpwSpeDef* spe = vpwSpeFor(VPW_MODULES[idx].emu_idx, profile, n);
    if (!spe || idxWanted >= n) return nullptr;
    return &spe[idxWanted];
}

// Decode one VpwDsItem's engineering value from a 6-byte "6A 01" live-data block.
static float vpwDecodeDs(const VpwDsItem& it, const uint8_t* blk, uint8_t blkLen, bool& ok) {
    ok = false;
    if (it.pos0 >= blkLen) return 0.0f;
    uint32_t raw;
    if (it.kind == VPW_U16 && it.pos1 != 0xFF && it.pos1 < blkLen) {
        raw = ((uint32_t)blk[it.pos0] << 8) | blk[it.pos1];
    } else {
        raw = blk[it.pos0];
    }
    ok = true;
    if (it.kind == VPW_FLAG) return (raw & it.mask) ? 1.0f : 0.0f;
    // Mirrors the emulator's buildPidBlock() encoder exactly: NUM/ENUM apply offset
    // (raw = lroundf((v - offset) / scale)); VPW_U16 never does (raw = lroundf(v / scale)).
    // Applying offset to a U16 item here would decode a value the real ECU never sent.
    if (it.kind == VPW_U16) return (float)raw * it.scale;
    return (float)raw * it.scale + it.offset;   // VPW_NUM, VPW_ENUM (raw index as a float)
}

uint8_t VpwHandler::readLiveVpw(uint8_t addr, uint8_t profile, VpwLiveValue* out, uint8_t maxItems) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0 || !out || maxItems == 0) return 0;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t dsCount = 0;
    const VpwDsItem* ds = vpwDsFor(M.emu_idx, profile, dsCount);
    if (!ds) return 0;

    uint8_t n = 0;
    for (uint8_t i = 0; i < dsCount && n < maxItems; i++) {
        const VpwDsItem& it = ds[i];
        out[n].name = it.name;
        out[n].unit = it.unit;
        out[n].value = 0.0f;
        out[n].ok = false;
        out[n].kind = it.kind;
        out[n].enumOpts = nullptr;
        out[n].enumOptN = 0;
        if (it.kind == VPW_ENUM) {
            // A live ENUM item (e.g. TSSM's "Warn Alarm Sensitiv"/"Storage Mode Time") mirrors a
            // config value that also has its own special function of the same name, with the real
            // option-text list (e.g. VPW_TSSM_SENSE) - reuse that instead of showing a bare index.
            // Search two SPE sources: (1) the active profile's set (vpwSpeFor), then (2) the module's
            // full default set (M.spe). TSSM's option-bearing entries ("Warn Alarm Sensitiv" ->
            // VPW_TSSM_SENSE) live only in the module default VPW_SPE_TSSM, NOT in the profile-
            // selected VPW_SPE_TSSM_6/_9 that vpwSpeFor returns - so without (2) the name never
            // matches and the UI shows a bare "1.00" instead of "Low".
            uint8_t speN = 0;
            const VpwSpeDef* spe = vpwSpeFor(M.emu_idx, profile, speN);
            const VpwSpeDef* speSets[2] = { spe,     M.spe };
            uint8_t          speCnts[2] = { speN,    M.spe_count };
            for (uint8_t set = 0; set < 2 && out[n].enumOptN == 0; set++) {
                const VpwSpeDef* ss = speSets[set];
                if (!ss) continue;
                for (uint8_t s = 0; s < speCnts[set]; s++) {
                    // case-insensitive: the OBDSTAR DS vs SPEFUNC labels differ only in casing for
                    // some entries (DS "Storage Mode Time" vs SPEFUNC "storage Mode Time").
                    if (ss[s].nopt > 0 && strcasecmp(ss[s].name, it.name) == 0) {
                        out[n].enumOpts = ss[s].opts;
                        out[n].enumOptN = ss[s].nopt;
                        break;
                    }
                }
            }
        }

        uint8_t resp[10]; uint8_t rlen = 0;
        if (it.mode == VPW_MODE_READLIVE) {
            uint8_t pl[2] = { 0x01, it.pid };
            if (vpwExchange(M.ecu_addr, VPW_MODE_READLIVE, pl, 2, resp, sizeof(resp), rlen) && rlen >= 1) {
                // resp = [0x01, data(6)] - data starts at resp[1]
                bool ok = false;
                float v = vpwDecodeDs(it, resp + 1, (uint8_t)(rlen - 1), ok);
                out[n].value = v; out[n].ok = ok;
            }
        } else { // VPW_MODE_READID (0x3C) - some data-stream items are served from the ID/config block
            if (vpwExchange(M.ecu_addr, VPW_MODE_READID, &it.pid, 1, resp, sizeof(resp), rlen) && rlen >= 1) {
                // resp = [pid, data...] - data starts at resp[1]
                bool ok = false;
                float v = vpwDecodeDs(it, resp + 1, (uint8_t)(rlen - 1), ok);
                out[n].value = v; out[n].ok = ok;
            }
        }
        n++;
    }
    return n;
}

VpwSecResult VpwHandler::unlockVpw(uint8_t addr) {
    VpwSecResult r = {false, 0, false, false, 0};
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return r;
    const VpwModuleDef& M = VPW_MODULES[idx];

    // OBDSTAR's AccReleCmd=3C01,3C02,3C08 - the ECM (AccMode 0003) expects these ID-block reads
    // immediately before the 0x27 seed request; they prime the module's security state, and without
    // them the seed/key exchange is refused (the whole ECM special-function set is AccMode-0003).
    if (M.emu_idx == EMU_ECM) {
        uint8_t pre[3] = { 0x01, 0x02, 0x08 }; uint8_t pr[10]; uint8_t prl = 0;
        for (uint8_t i = 0; i < 3; i++) vpwExchange(M.ecu_addr, VPW_MODE_READID, &pre[i], 1, pr, sizeof(pr), prl, 200, 0);
    }

    uint8_t sub = 0x01;
    uint8_t resp[6]; uint8_t rlen = 0;
    if (!vpwExchange(M.ecu_addr, 0x27, &sub, 1, resp, sizeof(resp), rlen, 250)) return r;
    if (rlen < 3 || resp[0] != 0x01) return r;             // resp = [sub, seedHi, seedLo]
    uint16_t seed = ((uint16_t)resp[1] << 8) | resp[2];
    r.seedOk = true; r.seed = seed;

    uint8_t seedBytes[2] = { resp[1], resp[2] };
    uint8_t key[2] = {0, 0};
    bool haveKey = false;

    if (M.emu_idx == EMU_ABS) {
        uint16_t k = vpwAbsKeyForSeed(seed);
        key[0] = (uint8_t)(k >> 8); key[1] = (uint8_t)(k & 0xFF);
        haveKey = true; r.table = 4;   // MotoSys algorithm_0004
    } else if (M.emu_idx == EMU_BCM) {   // TSSM
        uint16_t k = vpwTssmKeyForSeed(seed);
        key[0] = (uint8_t)(k >> 8); key[1] = (uint8_t)(k & 0xFF);
        haveKey = true; r.table = 6;   // MotoSys algorithm_0006
    } else if (M.emu_idx == EMU_ECM) {
        uint8_t klen = 0;
        // Try the "New" table (4) first, falling back to "Old" (3) only if the ECU rejects it.
        if (vpwEcmComputeSecurityKeyTable(4, 0x00, seedBytes, 2, key, &klen) && klen == 2) { haveKey = true; r.table = 4; }
    }
    if (!haveKey) { key[0] = 0x00; key[1] = 0x00; }   // unknown module: best-effort zero key

    uint8_t pl[3] = { 0x02, key[0], key[1] };
    uint8_t resp2[4]; uint8_t rlen2 = 0;
    if (!vpwExchange(M.ecu_addr, 0x27, pl, 3, resp2, sizeof(resp2), rlen2, 250)) return r;
    r.keyExchanged = true;
    // resp2 = [0x02, status] for AccMode-0003 modules (ECM); other modules may just ack with no
    // status byte at all - treat "no explicit reject" as accepted, matching real-world OBDSTAR
    // behaviour this project's own emulator mirrors.
    bool rejected = (rlen2 >= 2 && resp2[0] == 0x02 && resp2[1] == VPW_KEY_REJECT);
    r.accepted = !rejected;

    // ECM: on an explicit reject, retry once with the "Old" table (3).
    if (rejected && M.emu_idx == EMU_ECM) {
        uint8_t klen = 0;
        if (vpwEcmComputeSecurityKeyTable(3, 0x00, seedBytes, 2, key, &klen) && klen == 2) {
            uint8_t pl2[3] = { 0x02, key[0], key[1] };
            uint8_t resp3[4]; uint8_t rlen3 = 0;
            if (vpwExchange(M.ecu_addr, 0x27, pl2, 3, resp3, sizeof(resp3), rlen3, 250)) {
                r.table = 3;
                r.accepted = !(rlen3 >= 2 && resp3[0] == 0x02 && resp3[1] == VPW_KEY_REJECT);
            }
        }
    }
    return r;
}

bool VpwHandler::controlActuatorVpw(uint8_t addr, uint8_t profile, uint8_t actIdx, bool turnOn, int16_t value) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return false;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t actN = 0;
    const VpwActDef* act = vpwActFor(M.emu_idx, profile, actN);
    if (!act || actIdx >= actN) return false;
    const VpwActDef& A = act[actIdx];

    // ECM (A-EFI) actuator sequencing, replicated byte-for-byte from the OBDSTAR EN_DIAG.lib ACT
    // table (MODULECONFIG_MOTORCYCLE_OBDSTARACT, group 645EF8/645F70):
    //  - Every on/off and adjust item ([01] Main relay, [02] Idle control, [04] Fan start) carries
    //    ActEnterCmd=3C01 - the A-EFI "link" command (NETLAYTER LINKCMD=3C01) the real tool sends to
    //    arm the actuator before driving it. Our engine never sent it, which is why an on/off item
    //    could be correctly addressed yet not actuate on the bench ECU (the ECU hadn't been linked for
    //    device control). Pulse items ([03] Gear box, [05] Fuel pump) have NO ActEnterCmd in the table,
    //    so they are fired directly.
    //  - The ActEnterExpress gate ("64638CF50101,01" = if(x1*256+x2>=150) abort) is purely the real
    //    tool's "Cannot execute test with Engine running" safety interlock - a tester-side check, not a
    //    bus frame. The bench emulator is always engine-off so it is always satisfied; we therefore do
    //    NOT read/block on it here (the earlier build that did had the comparison inverted AND starved
    //    the bus mutex, eating every ECM command).
    if (M.emu_idx == EMU_ECM && A.kind != VACT_PULSE) {
        uint8_t pid01 = 0x01; uint8_t lresp[8]; uint8_t llen = 0;
        vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid01, 1, lresp, sizeof(lresp), llen, 200, 0);
    }
    // Every OTHER module's actuators ALSO carry an OBDSTAR ActEnterCmd, and in every case it is that
    // item's own baseline/off frame - sent to put the ECU into device-control for that output before
    // the active (ON) frame, exactly like ECM's 3C01 link. Verified against EN_DIAG.lib ACT groups:
    //   ABS  (64638C): ActEnterCmd=AE01850000000000  == each item's ActValueMinCmd (all solenoids off)
    //   TSSM (646224/646260): ActEnterCmd = that item's own AE01xx00 off frame (Security Lamp AE012000,
    //                         Turn L AE010800, Turn R AE011000, Starter AE010200)
    //   SPEEDO (646860): All-Warning ActEnterCmd=AE02070000000000 ; LCD ActEnterCmd=AEA0800000000000,
    //                    AEA1800000000000 (both halves) ; Speedometer [01] has only an info prompt.
    // In all of these the ActEnterCmd is byte-identical to off[], so we replay it by sending off[]
    // first (plus the LCD's A1 half), but ONLY when turning ON - turning OFF already sends off[]. This
    // is what makes an on/off output actuate on the bench ECU rather than just being addressed.
    else if (turnOn && A.kind == VACT_ONOFF &&
             (M.emu_idx == EMU_ABS || M.emu_idx == EMU_BCM || M.emu_idx == EMU_SPDO ||
              M.emu_idx == EMU_INS || M.emu_idx == EMU_SPDM)) {
        if (A.offlen >= 2 && A.offlen <= 1 + VPW_MAX_PAYLOAD) {
            uint8_t ep[VPW_MAX_PAYLOAD]; memcpy(ep, A.off + 1, A.offlen - 1);
            uint8_t er[4]; uint8_t el = 0;
            vpwExchange(M.ecu_addr, A.off[0], ep, (uint8_t)(A.offlen - 1), er, sizeof(er), el, 200, 0);
            if ((M.emu_idx == EMU_SPDO || M.emu_idx == EMU_INS || M.emu_idx == EMU_SPDM) && A.menuid == 0x03 && A.off[1] == 0xA0) {   // LCD: A1 half too
                ep[0] = 0xA1;
                vpwExchange(M.ecu_addr, 0xAE, ep, (uint8_t)(A.offlen - 1), er, sizeof(er), el, 200, 0);
            }
        }
    }

    // A.on[]/A.off[] already include the leading 0xAE mode byte (captured verbatim from the real
    // tool), so the VPW frame's mode IS on[0]/off[0] and its payload is on[1..onlen-1]/off[1..offlen-1].
    // For pulse items off[] is the OBDSTAR "end" frame (Gear box -> global clear AE00; Fuel pump ->
    // AE012000); for on/off items on[]/off[] differ only by the control bit, as captured.
    const uint8_t* src = turnOn ? A.on : A.off;
    uint8_t srcLen = turnOn ? A.onlen : A.offlen;
    if (srcLen < 1 || srcLen > 1 + VPW_MAX_PAYLOAD) return false;

    uint8_t payload[VPW_MAX_PAYLOAD];
    memcpy(payload, src + 1, srcLen - 1);
    if ((A.kind == VACT_ADJUST || A.kind == VACT_ADJUST4) && A.var_pos != 0xFF && A.var_pos >= 1 && (A.var_pos - 1) < (srcLen - 1)) {
        // `value` is what the Web UI shows/accepts (OBDSTAR's ValueChanged domain - km/h, rpm, ...),
        // vmin..vmax. The wire byte an ADJUST/ADJUST4 item actually needs is a DIFFERENT number
        // whenever the catalog carries a calibration table (A.ncal/A.cal - e.g. Speedometer's 0-225
        // km/h mapped to wire 0x00-0x70, or ECM's Idle speed control's rpm = wire*8) - this used to
        // write the raw display value onto the wire unconverted, which was correct only for the
        // (rare) identity-scale case. vpwActDispToWire() is the exact inverse of vpwActWireToDisp()
        // (the function the emulator itself uses to decode a wire byte back to a display value), so
        // a write now round-trips through the same calibration points a read would.
        payload[A.var_pos - 1] = (uint8_t)vpwActDispToWire(A, value);
    }

    uint8_t resp[4]; uint8_t rlen = 0;
    bool ok = vpwExchange(M.ecu_addr, src[0] /* 0xAE */, payload, (uint8_t)(srcLen - 1), resp, sizeof(resp), rlen, 250);

    // SPEEDO "LCD display" ([03], group 646860) is a TWO-frame command in the OBDSTAR table: the
    // 0xAE A0 frame (above) drives one half of the LCD and a second 0xAE A1 frame drives the other
    // half - ActValueMaxCmd=AEA080FFFFFFFFFF,AEA180FFFFFFFFFF / ActValueMinCmd=AEA0800000000000,
    // AEA1800000000000. on[]/off[] can only hold the first (A0) frame, so without this the LCD only
    // ever half-lit. Emit the matching A1 frame right after, with the same FF/00 payload as the A0
    // frame we just sent (byte1 is the only difference, 0x80->0x80 stays, mode-subfn A0->A1).
    if ((M.emu_idx == EMU_SPDO || M.emu_idx == EMU_INS || M.emu_idx == EMU_SPDM) && A.menuid == 0x03 && srcLen >= 2 && src[1] == 0xA0) {
        uint8_t p2[VPW_MAX_PAYLOAD];
        memcpy(p2, src + 1, srcLen - 1);
        p2[0] = 0xA1;                      // second LCD half: AE A1 80 <same payload>
        uint8_t r2[4]; uint8_t rl2 = 0;
        vpwExchange(M.ecu_addr, 0xAE, p2, (uint8_t)(srcLen - 1), r2, sizeof(r2), rl2, 250);
    }
    return ok;
}

bool VpwHandler::readActuatorValueVpw(uint8_t addr, uint8_t profile, uint8_t actIdx, int16_t& value) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return false;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t actN = 0;
    const VpwActDef* act = vpwActFor(M.emu_idx, profile, actN);
    if (!act || actIdx >= actN) return false;
    const VpwActDef& A = act[actIdx];
    if (A.kind != VACT_ADJUST && A.kind != VACT_ADJUST4) return false;
    // ECM Idle speed control: OBDSTAR reads the current idle via ActCmd02=2A0111 - the same live PID
    // 0x11 "Idle speed - required" byte the data stream decodes (byte2 of the data block). Convert the
    // wire byte through the actuator's own cal table so it reads out in the same rpm the field writes.
    if (M.emu_idx == EMU_ECM && A.menuid == 0x02) {
        uint8_t pl[2] = { 0x01, 0x11 }; uint8_t resp[10]; uint8_t rlen = 0;
        if (!vpwExchange(M.ecu_addr, VPW_MODE_READLIVE, pl, 2, resp, sizeof(resp), rlen) || rlen < 4) return false;
        value = vpwActWireToDisp(A, resp[3]);   // resp=[01,d0,d1,d2,...]; d2=resp[3] is the idle wire byte
        return true;
    }
    return false;   // speedo/tacho are display drivers - no meaningful current value to read back
}

bool VpwHandler::readSpecialVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, int16_t& outValue) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return false;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t speN = 0;
    const VpwSpeDef* spe = vpwSpeFor(M.emu_idx, profile, speN);
    if (!spe || speIdx >= speN) return false;
    const VpwSpeDef& S = spe[speIdx];
    if (S.cmd_mode == 0x00) { outValue = S.def; return true; }   // pure action (no readable value)

    // ECM "Idle speed adjustment" (OBDSTAR 9425A0 [01], 800-1200 rpm). OBDSTAR's config for this item
    // is SpcMode=0027 with NO 3C/3B command - the current idle is read from LIVE data (2A 01 11), the
    // same byte the data stream and the "Idle speed control" output actuator use, not a 3C0C block
    // (the ECU doesn't serve 3C0C, which is why a 3C0C read returned "No ECU Response"). rpm = byte2*8.
    if (M.emu_idx == EMU_ECM && S.cmd_pid == 0x0C) {
        uint8_t pl[2] = { 0x01, 0x11 }; uint8_t r[10]; uint8_t rl = 0;
        if (!vpwExchange(M.ecu_addr, VPW_MODE_READLIVE, pl, 2, r, sizeof(r), rl) || rl < 4) return false;
        // r=[01,d0,d1,d2,...]; the idle wire byte is d2 (=r[3]). Decode it through OBDSTAR's EXACT
        // non-linear table (9425A0F6000A == vpwEcmIdleWireToRpm) - NOT byte*8. Wire 0 -> 1000 rpm.
        int32_t rpm = vpwEcmIdleWireToRpm(r[3]);
        outValue = (int16_t)(rpm >= 0 ? rpm : 0);
        return true;
    }

    // READS are PRE-security on every module: OBDSTAR reads the current value on entry (SpeEnterCmd /
    // SpcCmd01 / SpcReadCmd) BEFORE it runs the AccReleCmd/2701/2702 exchange, which it does only for
    // the WRITE. So a read must NOT unlock first - for ECM (whose whole set is AccMode-0003) unlocking
    // before the 3C15/3C16 read was both unnecessary and, if the unlock was refused, the reason the
    // read returned "No ECU Response". The write path still unlocks. (Non-ECM secure items, if any,
    // keep the pre-read unlock for safety.)
    if (S.secure && M.emu_idx != EMU_ECM && !unlockVpw(M.ecu_addr).accepted) return false;

    // A read ALWAYS goes via 0x3C (READID), regardless of S.cmd_mode - most catalog entries carry
    // 0x3B (the WRITE opcode) there, since that's what a write uses. Sending 0x3B as a read request
    // is itself a (garbage) write on the real ECU, which then answers with just "7B <pid>" - no
    // data - so the read always failed. Read and write always share the same pid (see the catalog's
    // own comments, e.g. "editable PIN (3C41/3B41)": 0x3C to read, 0x3B to write, same pid).
    //
    // Block-read (shared-byte) items need a priming "3C01" first. Confirmed from a live bus capture
    // (Radio 0x80/0x81, TSSM 0x31/0x37): a bare "3C<pid>" to one of these always answered with an
    // all-zero data block - matching OBDSTAR's own EN_DIAG.lib, which lists SpcInitialCmd=3C01 /
    // SpcCmd02=3C01 on every one of these menu entries right alongside SpcReadCmd/SpcPos. The module
    // apparently only populates these shared config bytes after a "3C01" priming read; a direct-value
    // item (spc_pos 0xFF, e.g. ECM Idle speed / VSS calibration) has no such field in the .lib and
    // isn't affected, so this is scoped to the block-read path only. Best-effort: ignore the result,
    // never let a failed/slow prime block the real read.
    if (S.spc_pos != 0xFF) {
        uint8_t pid01 = 0x01; uint8_t pResp[12]; uint8_t pLen = 0;
        vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid01, 1, pResp, sizeof(pResp), pLen, 150, 0);
    }
    uint8_t resp[12]; uint8_t rlen = 0;
    if (!vpwExchange(M.ecu_addr, VPW_MODE_READID, &S.cmd_pid, 1, resp, sizeof(resp), rlen, 250) || rlen < 1) return false;
    // resp = [pid, block...]
    int16_t v;
    if (S.spc_pos == 0xFF) {
        // A direct-value function whose range exceeds one byte (today, only ECM's "Vehicle Speed
        // Sensor Calibration", vmax 5000 p/mi) is written/read as a 2-byte big-endian value
        // (OBDSTAR SpcWriteCmd=3B15%04X / SpcEndCmd=3C15, ExpressTable 9425A0F60007 =
        // "y=(x1<<8)+x2") - every other direct-value function still fits one byte.
        if (S.vmax > 255) {
            if (rlen < 3) return false;
            // EXACTLY OBDSTAR's VSS decode (ExpressTable 9425A0F60007 "y=(x1<<8)+x2") - the raw 2-byte
            // value, shown as-is. (An earlier build added a [vmin,vmax] range check here that REJECTED
            // the ECU's real reply as "No ECU Response"; OBDSTAR applies no such filter.)
            v = (int16_t)(((uint16_t)resp[1] << 8) | resp[2]);
        } else {
            v = (rlen >= 2) ? resp[1] : 0;
        }
    } else {
        uint8_t bidx = vpwBlockIndex(S.spc_pos);
        if ((uint8_t)(bidx + 1) >= rlen) return false;
        v = resp[1 + bidx];
        if (S.wmask) v &= S.wmask;
    }
    // ECM "Idle speed adjustment" (cmd_pid 0x0C, direct byte): the wire byte is NOT the rpm itself -
    // OBDSTAR decodes it through a non-linear table (vpwEcmIdleWireToRpm, see vpw_ecm_catalog.h for
    // the formula and where it came from). Convert here so the Web UI shows a real rpm instead of
    // the raw register byte.
    if (M.emu_idx == EMU_ECM && S.cmd_pid == 0x0C && S.spc_pos == 0xFF) {
        int32_t rpm = vpwEcmIdleWireToRpm((uint8_t)v);
        v = (rpm >= 0) ? (int16_t)rpm : S.def;
    }
    outValue = v;
    return true;
}

bool VpwHandler::writeSpecialVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, int16_t value) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0) return false;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t speN = 0;
    const VpwSpeDef* spe = vpwSpeFor(M.emu_idx, profile, speN);
    if (!spe || speIdx >= speN) return false;
    const VpwSpeDef& S = spe[speIdx];

    uint8_t resp[4]; uint8_t rlen = 0;

    // Pure action (Key learn, Module Replacement, Radio pairing, ...): on the real bus there is no
    // separate "run" command for these - the SecurityAccess (0x27 01 seed / 0x27 02 key) exchange
    // itself IS the action, and the ECU performs it the instant it accepts the key (see vpw_sim.cpp's
    // "a security-gated action routine just ran" comment on its own 0x27 case). "Write" on one of
    // these in the Web UI just runs that exchange and reports whether the ECU accepted it.
    if (S.cmd_mode == 0x00) return unlockVpw(M.ecu_addr).accepted;

    // ECM "Idle speed adjustment" write = OBDSTAR SpeExitCmd=3B0C## AFTER the AccMode-0003 security
    // exchange: unlock (AccReleCmd 3C01/3C02/3C08 + 2701 seed + 2702 key, done in unlockVpw), then
    // write 3B 0C <rpm/8> (## is a single wire byte; idle rpm = wire*8, same scale as the data stream
    // and the output actuator). This replaces the earlier AE0420 guess.
    if (M.emu_idx == EMU_ECM && S.cmd_pid == 0x0C) {
        if (!unlockVpw(M.ecu_addr).accepted) return false;
        int16_t rpm = value; if (rpm < S.vmin) rpm = S.vmin; if (rpm > S.vmax) rpm = S.vmax;
        // ## wire byte = OBDSTAR's EXACT inverse table (vpwEcmIdleRpmToWire == inverse of 9425A0F6000B),
        // NOT rpm/8. e.g. 1200 rpm -> wire 0x19, 1000 -> 0x00.
        uint8_t pl[2] = { 0x0C, vpwEcmIdleRpmToWire(rpm) };
        return vpwExchange(M.ecu_addr, 0x3B, pl, 2, resp, sizeof(resp), rlen, 250);
    }

    // Auto-unlock before a secured read-modify-write too (today, only ECM's regular special
    // functions carry `secure`) - no manual "Security Unlock" step needed from the operator.
    if (S.secure && !unlockVpw(M.ecu_addr).accepted) return false;

    if (S.spc_pos == 0xFF) {
        // Direct value: 3B<pid><value>. For ECM's "Idle speed adjustment" the wire byte isn't the
        // rpm value - convert the requested rpm to the wire byte OBDSTAR's own (non-linear) table
        // would produce (see vpwEcmIdleWireToRpm/vpwEcmIdleRpmToWire in vpw_ecm_catalog.h); every
        // other direct-value special function keeps the byte == value identity it always had.
        if (S.vmax > 255) {
            // 2-byte big-endian direct value (see the matching comment in readSpecialVpw).
            uint8_t pl[3] = { S.cmd_pid, (uint8_t)(((uint16_t)value) >> 8), (uint8_t)(((uint16_t)value) & 0xFF) };
            return vpwExchange(M.ecu_addr, 0x3B, pl, 3, resp, sizeof(resp), rlen, 250);
        }
        uint8_t wire = (M.emu_idx == EMU_ECM && S.cmd_pid == 0x0C) ? vpwEcmIdleRpmToWire(value) : (uint8_t)value;
        uint8_t pl[2] = { S.cmd_pid, wire };
        return vpwExchange(M.ecu_addr, 0x3B, pl, 2, resp, sizeof(resp), rlen, 250);
    }

    // Shared config block: read-modify-write. Read the current block via 3C<pid>, patch this
    // item's byte (respecting wmask so sibling toggles in the same byte are preserved), write back.
    // Same "3C01" priming read as readSpecialVpw's block path (see its comment) - without it this
    // read-modify-write reads an all-zero block and silently clobbers any sibling toggle packed
    // into the same byte (e.g. Radio's Speaker Configuration and Intercom both live in 0x81).
    uint8_t pid01 = 0x01; uint8_t pResp[12]; uint8_t pLen = 0;
    vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid01, 1, pResp, sizeof(pResp), pLen, 150, 0);
    uint8_t rresp[12]; uint8_t rrlen = 0;
    if (!vpwExchange(M.ecu_addr, VPW_MODE_READID, &S.cmd_pid, 1, rresp, sizeof(rresp), rrlen, 250) || rrlen < 1) return false;

    uint8_t bidx = vpwBlockIndex(S.spc_pos);
    uint8_t block[VPW_MAX_PAYLOAD - 1];
    uint8_t blen = (uint8_t)(rrlen - 1);
    if (blen > sizeof(block)) blen = sizeof(block);
    memcpy(block, rresp + 1, blen);
    if ((uint8_t)(bidx + 1) > blen) blen = (uint8_t)(bidx + 1);   // grow if this byte is past what was read
    if (bidx >= sizeof(block)) return false;

    // ECM config items ([02]-[06], mode 0019) set the WHOLE byte at SpcPos to the value OBDSTAR's
    // SPCWriteValueExpress produces (Servomotor/Cruise/Side Stand y=x1 -> 0/1; EITMS 0/4; ACR 0/3 -
    // already encoded in each item's option values), not a masked bit. Other modules (Radio/TSSM)
    // legitimately pack siblings into one byte, so they keep the masked read-modify-write.
    if (M.emu_idx == EMU_ECM)       block[bidx] = (uint8_t)value;
    else if (S.wmask)               block[bidx] = (uint8_t)((block[bidx] & ~S.wmask) | (((uint8_t)value) & S.wmask));
    else                            block[bidx] = (uint8_t)value;

    uint8_t pl[VPW_MAX_PAYLOAD];
    pl[0] = S.cmd_pid;
    memcpy(pl + 1, block, blen);
    return vpwExchange(M.ecu_addr, 0x3B, pl, (uint8_t)(1 + blen), resp, sizeof(resp), rlen, 250);
}

// Hex-digit-value decode (standalone, C-style, matches this file's other small helpers) - used only
// by writeSpecialTextVpw's FOB-serial path below.
static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

// PIN (cmd_pid 0x41, 5 decimal digit VALUES not ASCII) / Key FOB serial (cmd_pid 0x70 or 0x72, a
// 12-byte serial read as two 6-byte halves at pid and pid+1) - see vpw_sim.cpp's mode-0x3C dispatch
// for the authoritative wire format this mirrors.
bool VpwHandler::readSpecialTextVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, char* outText, size_t outLen) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0 || !outText || outLen == 0) return false;
    outText[0] = '\0';
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t speN = 0;
    const VpwSpeDef* spe = vpwSpeFor(M.emu_idx, profile, speN);
    if (!spe || speIdx >= speN) return false;
    const VpwSpeDef& S = spe[speIdx];

    // Text READS are pre-security too (e.g. ECM VIN 3C0F/10/11 - OBDSTAR reads it on entry, before the
    // AccMode-0003 exchange); don't unlock before an ECM read. The write path still unlocks.
    if (S.secure && M.emu_idx != EMU_ECM && !unlockVpw(M.ecu_addr).accepted) return false;

    if (S.cmd_pid == 0x41) {   // Anti-theft PIN: 3C41 -> [pid, d0..d4] (decimal digit VALUES)
        if (outLen < 6) return false;
        uint8_t resp[8]; uint8_t rlen = 0;
        if (!vpwExchange(M.ecu_addr, VPW_MODE_READID, &S.cmd_pid, 1, resp, sizeof(resp), rlen, 250) || rlen < 6) return false;
        for (uint8_t i = 0; i < 5; i++) outText[i] = (char)('0' + (resp[1 + i] % 10));
        outText[5] = '\0';
        return true;
    }

    if (S.cmd_pid == 0x70 || S.cmd_pid == 0x72) {   // Key FOB serial: two 6-byte halves (pid, pid+1)
        if (outLen < 25) return false;
        uint8_t fob[12];
        for (uint8_t half = 0; half < 2; half++) {
            uint8_t pid = (uint8_t)(S.cmd_pid + half);
            uint8_t resp[8]; uint8_t rlen = 0;
            if (!vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid, 1, resp, sizeof(resp), rlen, 250) || rlen < 7) return false;
            memcpy(fob + half * 6, resp + 1, 6);
        }
        static const char* hx = "0123456789ABCDEF";
        for (uint8_t i = 0; i < 12; i++) { outText[i * 2] = hx[(fob[i] >> 4) & 0xF]; outText[i * 2 + 1] = hx[fob[i] & 0xF]; }
        outText[24] = '\0';
        return true;
    }

    if (S.cmd_pid == 0x0F) {   // VIN: 3C0F + 3C10 + 3C11 ASCII blocks, concatenated (17 chars)
        if (outLen < 18) return false;
        size_t tlen = 0;
        for (uint8_t p = 0x0F; p <= 0x11 && tlen < outLen - 1; p++) {
            uint8_t pid = p; uint8_t resp[24]; uint8_t rlen = 0;
            if (!vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid, 1, resp, sizeof(resp), rlen, 250) || rlen < 1) continue;
            uint8_t dlen = (uint8_t)(rlen - 1);
            while (dlen > 0 && (resp[dlen] == 0x00 || resp[dlen] == 0xFF)) dlen--;   // trim pad
            for (uint8_t z = 1; z <= dlen && tlen < outLen - 1; z++) {
                uint8_t b = resp[z];
                if (b >= 0x20 && b < 0x7F) outText[tlen++] = (char)b;
            }
        }
        outText[tlen] = '\0';
        return tlen > 0;
    }

    return false;   // not a text-shaped special function
}

bool VpwHandler::writeSpecialTextVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, const char* text) {
    int8_t idx = moduleIndexForAddr(addr);
    if (idx < 0 || !text) return false;
    const VpwModuleDef& M = VPW_MODULES[idx];
    uint8_t speN = 0;
    const VpwSpeDef* spe = vpwSpeFor(M.emu_idx, profile, speN);
    if (!spe || speIdx >= speN) return false;
    const VpwSpeDef& S = spe[speIdx];

    if (S.secure && !unlockVpw(M.ecu_addr).accepted) return false;

    size_t len = strlen(text);
    uint8_t resp[4]; uint8_t rlen = 0;

    if (S.cmd_pid == 0x41) {   // PIN: 3B41 -> [pid, d0..d4] (decimal digit VALUES), exactly 5 digits
        if (len != 5) return false;
        for (size_t i = 0; i < 5; i++) if (text[i] < '0' || text[i] > '9') return false;
        uint8_t pl[6];
        pl[0] = S.cmd_pid;
        for (size_t i = 0; i < 5; i++) pl[1 + i] = (uint8_t)(text[i] - '0');
        return vpwExchange(M.ecu_addr, 0x3B, pl, sizeof(pl), resp, sizeof(resp), rlen, 250);
    }

    if (S.cmd_pid == 0x70 || S.cmd_pid == 0x72) {   // Key FOB serial: 24 hex chars -> 12 bytes, two halves
        if (len != 24) return false;
        uint8_t fob[12];
        for (size_t i = 0; i < 12; i++) {
            int hi = hexVal(text[i * 2]);
            int lo = hexVal(text[i * 2 + 1]);
            if (hi < 0 || lo < 0) return false;
            fob[i] = (uint8_t)((hi << 4) | lo);
        }
        // Key FOB assignment bus flow (VPW TSSM, addr 0x40), per OBDSTAR's secured guided variant
        // but WITHOUT the PIN read (the user's step 2 is skipped):
        //   (1) 0C 40 F1 20            init / start-comms            -> 0C F1 40 60
        //   (3) 0C 40 F1 27 01         request seed                  -> 67 01 <seed>
        //   (4) 0C 40 F1 27 02 <key>   send key -> unlocked          -> 67 02
        //   (5) 0C 40 F1 3C 70/3C 72   read current serial (comms confirm, first half)
        //   (6) 0C 40 F1 3B 70 <b0..5> / 3B 71 <b6..11>  write new serial (FOB2 = 3B 72/3B 73)
        // Step 7 (read-back / "serial correct") is performed by the Web UI after this returns.
        // cmd_pid selects FOB1 (0x70 -> 3C70/3C71, 3B70/3B71) vs FOB2 (0x72 -> 3C72/3C73, 3B72/3B73);
        // the second 6-byte half always uses cmd_pid+1.
        // Step 0: OBDSTAR's guided-FOB "enter" broadcast, fired ONCE at the very start:
        //   0C FE F1 3F 55  (mode 0x3F to functional 0xFE, no data, CRC 55).
        // Fire-and-forget - no node answers a broadcast - so 0 retries / short timeout, reply ignored.
        { uint8_t er[4]; uint8_t el = 0; vpwExchange(0xFE, 0x3F, nullptr, 0, er, sizeof(er), el, 25, 0); }
        vpwInit(M.ecu_addr);                                                   // step 1
        if (!unlockVpw(M.ecu_addr).accepted) return false;                     // steps 3-4 (0x27 seed/key)
        uint8_t rc[8]; uint8_t rcl = 0;                                        // step 5: read current serial
        if (!vpwExchange(M.ecu_addr, VPW_MODE_READID, &S.cmd_pid, 1, rc, sizeof(rc), rcl, 250) || rcl < 7) return false;
        for (uint8_t half = 0; half < 2; half++) {                            // step 6: write both halves
            uint8_t pl[7];
            pl[0] = (uint8_t)(S.cmd_pid + half);
            memcpy(pl + 1, fob + half * 6, 6);
            if (!vpwExchange(M.ecu_addr, 0x3B, pl, sizeof(pl), resp, sizeof(resp), rlen, 250)) return false;
        }
        return true;
    }

    if (S.cmd_pid == 0x0F) {   // VIN write: 17 chars -> 3B0F / 3B10 / 3B11, split by the ECU's own
        // per-PID block lengths (learned from a read), each block null-padded to its full length.
        // OBDSTAR: SpcVin01=3C0F|3C10|3C11, SpcWriteCmd01=3B0F, 02=3B10, 03=3B11 (SpcMode=0050).
        if (len != 17) return false;
        for (size_t i = 0; i < 17; i++) if (text[i] < 0x20 || text[i] >= 0x7F) return false;   // ASCII only
        uint8_t blk[3] = {0,0,0};
        for (uint8_t h = 0; h < 3; h++) {
            uint8_t pid = (uint8_t)(0x0F + h); uint8_t r[24]; uint8_t rl = 0;
            if (vpwExchange(M.ecu_addr, VPW_MODE_READID, &pid, 1, r, sizeof(r), rl, 250) && rl >= 1) blk[h] = (uint8_t)(rl - 1);
        }
        if ((uint16_t)blk[0] + blk[1] + blk[2] < 17) { blk[0] = 6; blk[1] = 6; blk[2] = 5; }   // fallback split
        size_t pos = 0;
        for (uint8_t h = 0; h < 3; h++) {
            uint8_t bl = blk[h]; if (bl > 20) bl = 20;
            uint8_t pl[1 + 20]; pl[0] = (uint8_t)(0x0F + h);
            for (uint8_t z = 0; z < bl; z++) pl[1 + z] = (pos < 17) ? (uint8_t)text[pos++] : 0x00;
            if (!vpwExchange(M.ecu_addr, 0x3B, pl, (uint8_t)(1 + bl), resp, sizeof(resp), rlen, 250)) return false;
        }
        return true;
    }

    return false;   // not a text-shaped special function
}

// One request/response exchange with an explicit priority/header byte and retry count. Used by the
// guided VPW procedures (vpw_proc.cpp), which replay OBDSTAR frames byte-for-byte - including the one
// ABS link frame the real tool sends with header 0x6C instead of 0x0C. The reply is accepted with
// either the same header or the normal 0x0C.
bool VpwHandler::rawFrameVpw(uint8_t priority, uint8_t addr, uint8_t mode, const uint8_t* payload, uint8_t payloadLen,
                             uint8_t* respBuf, uint8_t respBufMax, uint8_t& respLen, uint32_t timeoutMs, uint8_t retries) {
    if (vpwBlockedByJob()) return false;          // an ECM map job owns the bus
    if (!s_vpwBusMutex) s_vpwBusMutex = xSemaphoreCreateMutex();
    if (s_vpwBusMutex && xSemaphoreTake(s_vpwBusMutex, portMAX_DELAY) != pdTRUE) return false;
    bool ok = vpwExchangeLocked(addr, mode, payload, payloadLen, respBuf, respBufMax, respLen, timeoutMs, retries, priority);
    s_vpwLastActivityMs = millis();
    if (s_vpwBusMutex) xSemaphoreGive(s_vpwBusMutex);
    return ok;
}

int VpwHandler::rawFramesVpw(const uint8_t* frame, uint8_t len, uint32_t lockTimeoutMs, uint32_t respTimeoutMs,
                             FrameSink sink, void* ctx) {
    if (!s_ready || !frame || len < 4 || len > 3 + 1 + VPW_MAX_PAYLOAD) return -2;
    if (!s_vpwBusMutex) s_vpwBusMutex = xSemaphoreCreateMutex();
    if (vpwBlockedByJob()) return -1;             // an ECM map job owns the bus
    if (!s_vpwBusMutex || xSemaphoreTake(s_vpwBusMutex, pdMS_TO_TICKS(lockTimeoutMs)) != pdTRUE) return -1;
    int accepted = 0;
    if (!VpwPhy::send(frame, len)) {
        accepted = -2;
    } else {
        const uint32_t start = millis();
        uint32_t windowStart = start;
        for (;;) {
            const uint32_t now = millis();
            if (now - windowStart >= respTimeoutMs || now - start >= 3000) break;
            const uint32_t left = respTimeoutMs - (now - windowStart);
            uint8_t in[16];
            int n = VpwPhy::recv(in, sizeof(in), left > 80 ? 80 : left);
            if (n < 0) { if (n == -3) delay(5); continue; }   // timeout slice / CRC error / arm error
            if (n < 4) continue;
            if (sink && sink(in, (uint8_t)n, ctx)) { accepted++; windowStart = millis(); }
        }
    }
    s_vpwLastActivityMs = millis();
    xSemaphoreGive(s_vpwBusMutex);
    return accepted;
}

bool VpwHandler::rawTransactionVpw(uint8_t addr, uint8_t mode, const uint8_t* payload, uint8_t payloadLen,
                                    uint8_t* respBuf, uint8_t respBufMax, uint8_t& respLen, uint32_t timeoutMs) {
    return vpwExchange(addr, mode, payload, payloadLen, respBuf, respBufMax, respLen, timeoutMs);
}

// ---- exclusive bus reservation for long jobs (ECM map backup/restore) ----------------------------------------
bool VpwHandler::busLock(uint32_t timeoutMs) {
    if (!s_vpwBusMutex) s_vpwBusMutex = xSemaphoreCreateMutex();
    if (!s_vpwBusMutex || xSemaphoreTake(s_vpwBusMutex, pdMS_TO_TICKS(timeoutMs)) != pdTRUE) return false;
    s_vpwJobOwner = xTaskGetCurrentTaskHandle();
    return true;
}
void VpwHandler::busUnlock() {
    if (s_vpwJobOwner != xTaskGetCurrentTaskHandle()) return;
    s_vpwJobOwner = nullptr;
    s_vpwLastActivityMs = millis();
    if (s_vpwBusMutex) xSemaphoreGive(s_vpwBusMutex);
}
bool VpwHandler::busReserved() { return s_vpwJobOwner != nullptr; }
