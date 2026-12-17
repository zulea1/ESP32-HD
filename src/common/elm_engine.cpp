/**
 * ============================================================================
 * File      : src/common/elm_engine.cpp
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2)
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * Version   : see FIRMWARE_VERSION_STR / FIRMWARE_BUILD_NUM_STR in src/common/config.h
 * ============================================================================
 * ELM327 command interpreter - see elm_engine.h. Pure C++ (no Arduino), also built on the PC
 * by tools/host_test_elm/.
 *
 * Output format follows the ELM327 v1.5 data sheet:
 *   - every response line ends with CR (CR LF with ATL1), the prompt is "<CR>>"
 *   - CAN, headers off, single frame :  41 00 BE 3E B8 11
 *   - CAN, headers off, multi frame  :  014 / 0: 49 02 01 31 44 34 / 1: ... (CAF1 formatting)
 *   - CAN, headers on                :  7E8 06 41 00 BE 3E B8 11 (one line per CAN frame)
 *   - VPW, headers off               :  41 00 BE 3E B8 11
 *   - VPW, headers on                :  48 6B 10 41 00 BE 3E B8 11 <CRC>
 * ============================================================================
 */
#include "elm_engine.h"

#include <string.h>
#include <stdio.h>
#include <ctype.h>

const char *const ElmEngine::ID_STRING = "ELM327 v1.5";

static const uint8_t ELM_PROTO_VPW = 2;
static const uint8_t ELM_PROTO_CAN = 6;

static int hexVal(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Parses exactly the whole of `s` as hex (1..maxDigits digits). Returns digit count, 0 on error.
static uint8_t parseHexArg(const char *s, uint8_t maxDigits, uint32_t &val) {
    val = 0;
    uint8_t n = 0;
    for (; *s; ++s) {
        int v = hexVal(*s);
        if (v < 0 || n >= maxDigits) return 0;
        val = (val << 4) | (uint32_t)v;
        n++;
    }
    return n;
}

// SAE J1850 CRC-8 (same definition as VpwPhy::crc8), only for printing the CRC byte with ATH1.
static uint8_t j1850Crc(const uint8_t *d, uint8_t n) {
    uint8_t crc = 0xFF;
    for (uint8_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
    }
    return (uint8_t)(crc ^ 0xFF);
}

void ElmEngine::begin(const ElmBus &bus, WriteFn write, void *writeCtx) {
    m_bus = bus;
    m_write = write;
    m_wctx = writeCtx;
    reset();
}

void ElmEngine::reset() {
    m_echo = true;  m_lf = false; m_spaces = true; m_headers = false; m_dlc = false;
    m_awaitBrd = false;
    m_caf = true; m_cfc = true; m_resp = true;
    m_filtSet = false; m_filtId = 0; m_filtMask = 0x7FF;
    m_fcMode = 0; m_fcHdr = 0; m_fcLen = 0;
    m_adaptive = true; m_functional = false;
    m_rxRemain = 0; m_rxBs = 0; m_rxBsCount = 0; m_txRemain = 0; m_txBs = 0; m_txBsCount = 0; m_txSt = 0;
    if (m_bus.canRawMode) m_bus.canRawMode(m_bus.ctx, false);
    m_proto = 0;    m_auto = true; m_active = 0;
    m_hdrSet = false;
    m_hdr[0] = 0x68; m_hdr[1] = 0x6A; m_hdr[2] = 0xF1;
    m_vpwRx = 0;
    m_st = 0x32;
    m_len = 0; m_overflow = false;
    m_line[0] = '\0';
    m_last[0] = '\0';
    m_lastResp[0] = '\0'; m_respLen = 0; m_capture = false;
}

void ElmEngine::out(const char *s) {
    if (!s || !*s) return;
    if (m_capture) {                                  // keep the first line of an OBD answer for the status page
        for (const char *p = s; *p; ++p) {
            if (*p == '\r' || *p == '\n') { m_capture = false; break; }
            if (m_respLen < sizeof(m_lastResp) - 1) { m_lastResp[m_respLen++] = *p; m_lastResp[m_respLen] = '\0'; }
        }
    }
    if (m_write) m_write(s, strlen(s), m_wctx);
}

void ElmEngine::info(Info &i) const {
    i.lastCmd = m_last; i.lastResp = m_lastResp;
    i.noData = m_noData; i.busBusy = m_busBusy; i.errors = m_errors;
    i.timeoutMs = (uint32_t)m_st * 4U;
    i.echo = m_echo; i.headers = m_headers; i.spaces = m_spaces; i.linefeeds = m_lf;
    i.headerSet = m_hdrSet;
    i.rawCan = !m_caf;
    i.header[0] = m_hdr[0]; i.header[1] = m_hdr[1]; i.header[2] = m_hdr[2];
}
void ElmEngine::eol() { out(m_lf ? "\r\n" : "\r"); }
void ElmEngine::prompt() { eol(); out(">"); }

void ElmEngine::hexBytes(const uint8_t *b, size_t n, bool leadingSep) {
    char t[4];
    for (size_t i = 0; i < n; i++) {
        snprintf(t, sizeof(t), (m_spaces && (i > 0 || leadingSep)) ? " %02X" : "%02X", b[i]);
        out(t);
    }
}

void ElmEngine::setCaf(bool formatted) {
    if (m_caf == formatted) return;
    m_caf = formatted;
    if (m_bus.canRawMode) m_bus.canRawMode(m_bus.ctx, !formatted);
}

void ElmEngine::protocolName(char *buf, size_t n) const {
    const uint8_t p = m_auto ? m_active : m_proto;
    const char *name = (p == ELM_PROTO_CAN) ? "ISO 15765-4 (CAN 11/500)" : (p == ELM_PROTO_VPW) ? "SAE J1850 VPW" : "";
    if (m_auto) snprintf(buf, n, *name ? "AUTO, %s" : "AUTO", name);
    else        snprintf(buf, n, "%s", name);
}

void ElmEngine::feed(const uint8_t *data, size_t n) {
    for (size_t i = 0; i < n; i++) {
        char c = (char)data[i];
        if (c == '\r') { execLine(); continue; }
        if ((uint8_t)c <= 0x20 || (uint8_t)c >= 0x7F) continue;   // spaces, LF, control chars: ignored (ELM behaviour)
        if (m_len >= sizeof(m_line) - 1) { m_overflow = true; continue; }
        m_line[m_len++] = (char)toupper((unsigned char)c);
    }
}

void ElmEngine::execLine() {
    m_line[m_len] = '\0';
    const bool overflow = m_overflow;
    m_len = 0; m_overflow = false;

    if (m_echo) { out(m_line); eol(); }

    if (m_awaitBrd) {
        // ATBRD handshake: the client confirms the "new baud rate" with a CR. Over TCP there is no
        // baud rate, so any line counts as the confirmation.
        m_awaitBrd = false;
        line("OK");
        prompt();
        return;
    }
    if (overflow) { line("?"); prompt(); return; }

    if (m_line[0] == '\0') {
        if (m_last[0] == '\0') { prompt(); return; }
        memcpy(m_line, m_last, sizeof(m_line));       // empty line repeats the previous command
    } else {
        memcpy(m_last, m_line, sizeof(m_last));
    }

    if (m_line[0] == 'A' && m_line[1] == 'T') {
        execAt(m_line + 2);
        if (m_awaitBrd) return;                        // ATBRD: no prompt until the client confirms
    } else {
        execObd(m_line);
    }
    prompt();
}

void ElmEngine::execAt(const char *c) {
    uint32_t v = 0;
    auto is = [&](const char *k) { return strcmp(c, k) == 0; };
    auto pre = [&](const char *k) { return strncmp(c, k, strlen(k)) == 0; };

    // ---- identity / reset ----
    if (is("Z") || is("WS")) { reset(); eol(); line(ID_STRING); return; }
    if (is("D"))  { bool e = m_echo; reset(); m_echo = e; line("OK"); return; }
    if (is("I"))  { line(ID_STRING); return; }
    if (is("@1")) { line("ESP32-HD ELM327 over TCP"); return; }

    // ---- formatting flags ----
    if (is("E0") || is("E1")) { m_echo    = c[1] == '1'; line("OK"); return; }
    if (is("L0") || is("L1")) { m_lf      = c[1] == '1'; line("OK"); return; }
    if (is("S0") || is("S1")) { m_spaces  = c[1] == '1'; line("OK"); return; }
    if (is("H0") || is("H1")) { m_headers = c[1] == '1'; line("OK"); return; }
    if (is("D0") || is("D1")) { m_dlc     = c[1] == '1'; line("OK"); return; }

    // Accepted, no effect here: memory, responses, adaptive timing, auto-receive, long messages,
    // normal length, protocol close, variable DLC, auto-formatting/flow-control ON (our defaults),
    // CAN receive address reset.
    if (is("AT0") || is("AT1") || is("AT2")) { m_adaptive = c[2] != '0'; line("OK"); return; }   // adaptive timing (raw CAN mode)
    if (is("RV")) {
        // Battery voltage: the board has no voltage input, so it is read from the ECM (formatted CAN
        // mode only); in raw mode / on VPW the last value read is returned. Unknown -> "?".
        const uint8_t p = m_auto ? m_active : m_proto;
        float volts = 0;
        if (m_bus.voltage && m_bus.voltage(m_bus.ctx, m_caf && p != ELM_PROTO_VPW, &volts)) {
            char b[12]; snprintf(b, sizeof(b), "%.1fV", (double)volts); line(b);
        } else line("?");
        return;
    }
    if (is("M0") || is("M1") ||
        is("AR") || is("AL") || is("NL") || is("PC") || is("V0") || is("V1") ||
        is("BI") || is("CSM0") || is("CSM1") || is("CEA")) { line("OK"); return; }

    // ---- CAN formatting / raw mode ----
    // ATCAF0: raw CAN frames - the client supplies all data bytes (PCI included) and gets every
    // received frame back unformatted, so it can run its own ISO-TP (multi-frame requests, flash
    // programs). ATCFC: automatic Flow Control after a First Frame (raw mode; formatted mode always
    // does it). ATR0: send without waiting for an answer (raw mode).
    if (is("CAF0") || is("CAF1")) {
        if (c[3] == '0' && !m_bus.canRaw) { line("?"); return; }
        setCaf(c[3] == '1'); line("OK"); return;
    }
    if (is("CFC0") || is("CFC1")) { m_cfc = c[3] == '1'; line("OK"); return; }
    if (is("R0") || is("R1"))     { m_resp = c[1] == '1'; line("OK"); return; }
    // ATMA: monitor CAN until the client sends any character (used by clients to sit out long waits,
    // e.g. an erase or a "response pending" sequence). Frames are printed like raw-mode replies.
    if (is("MA")) {
        const uint8_t p = m_auto ? m_active : m_proto;
        if (p == ELM_PROTO_VPW || !m_bus.canMonitor) { line("?"); return; }
        const int r = m_bus.canMonitor(m_bus.ctx, m_filtSet ? m_filtId : 0, m_filtSet ? m_filtMask : 0, &ElmEngine::rawSink, this);
        if (r == -1) { m_busBusy++; line("BUS BUSY"); return; }
        if (r == -2) { m_errors++; line("CAN ERROR"); return; }
        line("STOPPED");
        return;
    }
    // Receive filter: ATCRA hhh (exact id), ATCRA (back to automatic), ATCF hhh + ATCM hhh (id + mask).
    if (is("CRA")) { m_filtSet = false; m_filtMask = 0x7FF; line("OK"); return; }
    if (pre("CRA") && parseHexArg(c + 3, 3, v) == 3) { m_filtSet = true; m_filtId = (uint16_t)v; m_filtMask = 0x7FF; line("OK"); return; }
    if (pre("CF") && !pre("CFC") && parseHexArg(c + 2, 3, v) == 3) { m_filtSet = true; m_filtId = (uint16_t)v; line("OK"); return; }
    if (pre("CM") && parseHexArg(c + 2, 3, v) == 3) { m_filtSet = true; m_filtMask = (uint16_t)v; line("OK"); return; }
    // Flow Control: ATFCSH hhh (id), ATFCSD 1..5 bytes, ATFCSM 0 (30 00 00 to the request id) /
    // 1 (user id + data) / 2 (user data, automatic id).
    if (pre("FCSH") && parseHexArg(c + 4, 3, v) == 3) { m_fcHdr = (uint16_t)v; line("OK"); return; }
    if (pre("FCSD")) {
        const char *a = c + 4;
        const size_t nd = strlen(a);
        if (nd < 2 || nd > 10 || (nd & 1)) { line("?"); return; }
        for (size_t k = 0; k < nd; k++) if (hexVal(a[k]) < 0) { line("?"); return; }
        m_fcLen = (uint8_t)(nd / 2);
        for (uint8_t k = 0; k < m_fcLen; k++) m_fcData[k] = (uint8_t)((hexVal(a[2 * k]) << 4) | hexVal(a[2 * k + 1]));
        line("OK"); return;
    }
    if (pre("FCSM") && parseHexArg(c + 4, 1, v) == 1 && v <= 2) {
        if ((v == 1 && (m_fcHdr == 0 || m_fcLen == 0)) || (v == 2 && m_fcLen == 0)) { line("?"); return; }
        m_fcMode = (uint8_t)v; line("OK"); return;
    }

    // UART baud-rate commands: the TCP link has no UART, so they are acknowledged like a real
    // ELM327 does and change nothing (ATBRD: "OK", ID string, then OK after the client's CR).
    if (pre("BRD") && parseHexArg(c + 3, 2, v) == 2) { line("OK"); line(ID_STRING); m_awaitBrd = true; return; }
    if (pre("BRT") && parseHexArg(c + 3, 2, v) == 2) { line("OK"); return; }

    // ISO 9141 / ISO 14230 settings: harmless to accept (those protocols are not supported, so the
    // values are never used), and some apps abort their init sequence on "?".
    if (is("KW") || is("KW0") || is("KW1") || is("IB10") || is("IB48") || is("IB96") ||
        (pre("SW") && parseHexArg(c + 2, 2, v) == 2) ||
        (pre("IIA") && parseHexArg(c + 3, 2, v) == 2) ||
        pre("WM")) { line("OK"); return; }

    // ---- timing ----
    if (pre("ST") && parseHexArg(c + 2, 2, v) == 2) { m_st = v ? (uint8_t)v : 0x32; line("OK"); return; }

    // ---- headers / addresses ----
    if (pre("SH")) {
        uint8_t nd = parseHexArg(c + 2, 6, v);
        if (nd == 3) { m_hdr[0] = 0; m_hdr[1] = (uint8_t)(v >> 8); m_hdr[2] = (uint8_t)v; m_hdrSet = true; line("OK"); return; }
        if (nd == 6) { m_hdr[0] = (uint8_t)(v >> 16); m_hdr[1] = (uint8_t)(v >> 8); m_hdr[2] = (uint8_t)v; m_hdrSet = true; line("OK"); return; }
        line("?"); return;
    }
    if ((pre("SR") || pre("RA")) && parseHexArg(c + 2, 2, v) == 2) { m_vpwRx = (uint8_t)v; line("OK"); return; }

    // ---- protocol ----
    if (pre("SP") || pre("TP")) {
        const char *a = c + 2;
        bool autoForm = false;
        if (*a == 'A') { autoForm = true; a++; }
        if (a[0] == '\0' || a[1] != '\0') { line("?"); return; }
        const char p = a[0];
        if (p == '0') { m_proto = 0; m_auto = true; m_active = 0; line("OK"); return; }
        if (p == '2' || p == '6') {
            m_proto = (uint8_t)(p - '0');
            m_auto = autoForm;
            m_active = autoForm ? 0 : m_proto;
            line("OK"); return;
        }
        line("?"); return;   // 1,3,4,5,7,8,9,A,B,C: not supported by this hardware
    }
    if (is("DP"))  { char b[40]; protocolName(b, sizeof(b)); line(b); return; }
    if (is("DPN")) {
        const uint8_t p = m_auto ? (m_active ? m_active : m_proto) : m_proto;
        char b[4]; snprintf(b, sizeof(b), m_auto ? "A%X" : "%X", p); line(b); return;
    }

    // Everything else (ATCS, ATPP*, ATLP, ATSI/ATFI, ATBD, ...): not
    // implemented in this version.
    line("?");
}

void ElmEngine::execObd(const char *c) {
    uint8_t d[8];
    size_t nd = strlen(c);
    for (size_t i = 0; i < nd; i++) if (hexVal(c[i]) < 0) { line("?"); return; }
    uint8_t respCount = 0;
    if (nd & 1) {
        if (nd < 3) { line("?"); return; }
        nd--;                                   // trailing single digit = "number of responses" hint (ELM v1.3+)
        respCount = (uint8_t)hexVal(c[nd]);
    }
    const uint8_t n = (uint8_t)(nd / 2);
    const uint8_t p0 = m_auto ? m_active : m_proto;
    const bool raw = !m_caf && p0 != ELM_PROTO_VPW;     // raw CAN frames (ATCAF0): up to 8 bytes, no search
    if (n == 0 || n > (raw ? 8 : 7)) { line("?"); return; }
    for (uint8_t i = 0; i < n; i++) d[i] = (uint8_t)((hexVal(c[2 * i]) << 4) | hexVal(c[2 * i + 1]));
    m_requests++;
    m_respLen = 0; m_lastResp[0] = '\0'; m_capture = true;

    if (raw) {
        if (m_auto && m_active == 0) m_active = ELM_PROTO_CAN;
        runCanRaw(d, n, respCount);
        m_capture = false;
        return;
    }
    const uint8_t p = m_auto ? m_active : m_proto;
    if (p == ELM_PROTO_CAN) { runCan(d, n, false); m_capture = false; return; }
    if (p == ELM_PROTO_VPW) { runVpw(d, n, false); m_capture = false; return; }

    // Automatic protocol, not found yet: try the preferred bus, then the other one.
    line("SEARCHING...");
    m_respLen = 0; m_lastResp[0] = '\0'; m_capture = true;       // skip the SEARCHING... line
    uint8_t first = m_proto;
    if (first != ELM_PROTO_CAN && first != ELM_PROTO_VPW)
        first = (m_bus.preferred && m_bus.preferred(m_bus.ctx) == ELM_PROTO_VPW) ? ELM_PROTO_VPW : ELM_PROTO_CAN;
    const uint8_t order[2] = { first, (uint8_t)(first == ELM_PROTO_CAN ? ELM_PROTO_VPW : ELM_PROTO_CAN) };
    for (uint8_t i = 0; i < 2; i++) {
        const int r = (order[i] == ELM_PROTO_CAN) ? runCan(d, n, true) : runVpw(d, n, true);
        if (r == 1) { m_active = order[i]; m_capture = false; return; }
        if (r == -1) { m_capture = false; return; }                    // bus busy: already reported, stop the search
    }
    m_errors++;
    line("UNABLE TO CONNECT");
    m_capture = false;
}

int ElmEngine::runCan(const uint8_t *d, uint8_t n, bool searching) {
    if (!m_bus.can) { if (!searching) line("CAN ERROR"); return -2; }
    const uint16_t txId = m_hdrSet ? (uint16_t)(((m_hdr[1] & 0x07) << 8) | m_hdr[2]) : 0x7DF;
    uint8_t resp[96];
    uint16_t len = 0, rxId = 0;
    const int r = m_bus.can(m_bus.ctx, txId, d, n, (uint32_t)m_st * 4U, resp, sizeof(resp), &len, &rxId);
    if (r == -1) { m_busBusy++; line("BUS BUSY"); return -1; }
    if (r == -2) { if (!searching) { m_errors++; line("CAN ERROR"); } return -2; }
    if (r != 1 || len == 0) { if (!searching) { m_noData++; line("NO DATA"); } return 0; }
    if (rxId == 0) rxId = (txId == 0x7DF) ? 0x7E8 : (uint16_t)(txId + 8);

    char t[16];
    if (!m_headers) {
        if (len <= 7) { hexBytes(resp, len, false); eol(); return 1; }
        snprintf(t, sizeof(t), "%03X", len); line(t);
        uint16_t idx = 0; uint8_t seq = 0;
        while (idx < len) {
            const uint16_t chunk = (seq == 0) ? 6 : 7;
            const uint16_t take = (uint16_t)((len - idx) < chunk ? (len - idx) : chunk);
            snprintf(t, sizeof(t), "%X:", seq & 0x0F); out(t);
            hexBytes(resp + idx, take, true); eol();
            idx += take; seq = (uint8_t)((seq + 1) & 0x0F);
        }
        return 1;
    }

    // Headers on: one line per CAN frame (rebuilt from the reassembled payload; padding not shown).
    uint8_t f[8];
    auto frameLine = [&](const uint8_t *fb, uint8_t fn) {
        snprintf(t, sizeof(t), "%03X", rxId); out(t);
        if (m_dlc) out(m_spaces ? " 8" : "8");
        hexBytes(fb, fn, true); eol();
    };
    if (len <= 7) {
        f[0] = (uint8_t)len; memcpy(f + 1, resp, len);
        frameLine(f, (uint8_t)(len + 1));
        return 1;
    }
    f[0] = (uint8_t)(0x10 | ((len >> 8) & 0x0F)); f[1] = (uint8_t)len; memcpy(f + 2, resp, 6);
    frameLine(f, 8);
    uint16_t idx = 6; uint8_t sn = 1;
    while (idx < len) {
        const uint8_t take = (uint8_t)((len - idx) < 7 ? (len - idx) : 7);
        f[0] = (uint8_t)(0x20 | sn); memcpy(f + 1, resp + idx, take);
        frameLine(f, (uint8_t)(take + 1));
        idx += take; sn = (uint8_t)((sn + 1) & 0x0F);
    }
    return 1;
}

// How long to keep listening after a received raw frame (0 = the exchange is over).
static const uint32_t ELM_RAW_TAIL_PHYS_MS = 0;      // complete reply to a physical request: prompt at once (one ECU, nothing more to come)
static const uint32_t ELM_RAW_TAIL_FUNC_MS = 60;     // after a complete reply to a 7DF request (other ECUs may follow)
static const uint32_t ELM_RAW_PENDING_MS   = 5000;   // after NRC 0x78 (response pending)

uint32_t ElmEngine::rawNextWindow(const uint8_t *f, uint8_t dlc) {
    const uint32_t st = (uint32_t)m_st * 4U;
    if (!m_adaptive || dlc < 1) return st;
    const uint32_t stCf = st < 100 ? 100 : st;                   // between consecutive frames of one message
    const uint32_t tail = m_functional ? ELM_RAW_TAIL_FUNC_MS : ELM_RAW_TAIL_PHYS_MS;
    switch (f[0] >> 4) {
        case 0x0:                                                // Single Frame: reply complete...
            if (dlc >= 4 && f[1] == 0x7F && f[3] == 0x78) return ELM_RAW_PENDING_MS;   // ...unless "response pending"
            return tail;
        case 0x1: {                                              // First Frame of a multi-frame reply
            const uint16_t total = (uint16_t)(((f[0] & 0x0F) << 8) | (dlc >= 2 ? f[1] : 0));
            m_rxRemain = total > 6 ? (uint16_t)(total - 6) : 0;
            m_rxBs = 0; m_rxBsCount = 0;
            return m_cfc ? stCf : 0;                             // auto FC: CFs follow; otherwise the client must send FC first
        }
        case 0x2:                                                // Consecutive Frame
            if (m_rxRemain == 0) return st;
            m_rxRemain = (uint16_t)(m_rxRemain > 7 ? m_rxRemain - 7 : 0);
            if (m_rxRemain == 0) return tail;                    // message complete
            if (m_rxBs && ++m_rxBsCount >= m_rxBs) return 0;     // block complete: the client sends the next FC
            return stCf;
        case 0x3:                                                // Flow Control for the client's multi-frame request
            if ((f[0] & 0x0F) == 1) return stCf;                 // WAIT: another FC follows
            m_txBs = dlc >= 2 ? f[1] : 0; m_txBsCount = 0;
            m_txSt = dlc >= 3 ? f[2] : 0;
            return 0;                                            // the client may send its Consecutive Frames now
        default:
            return st;
    }
}

uint32_t ElmEngine::rawSink(uint16_t rxId, const uint8_t *data, uint8_t dlc, void *ctx) {
    ElmEngine *self = static_cast<ElmEngine *>(ctx);
    if (self->m_headers) {
        char t[8];
        snprintf(t, sizeof(t), "%03X", rxId); self->out(t);
        if (self->m_dlc) { snprintf(t, sizeof(t), self->m_spaces ? " %u" : "%u", dlc); self->out(t); }
        self->hexBytes(data, dlc, true);
    } else {
        self->hexBytes(data, dlc, false);
    }
    self->eol();
    return self->rawNextWindow(data, dlc);
}

// Follows the ISO-TP framing of the frame the client is about to send. Returns false when no reply
// can follow it (a Consecutive Frame that is not the last of its message / block), so the adapter
// does not have to sit out the whole timeout for each of them.
bool ElmEngine::rawPlanTx(const uint8_t *d, uint8_t n, uint8_t &postDelayMs) {
    postDelayMs = 0;
    if (!m_adaptive) return true;
    switch (d[0] >> 4) {
        case 0x0: m_txRemain = 0; m_rxRemain = 0; return true;
        case 0x1: {
            const uint16_t total = (uint16_t)(((d[0] & 0x0F) << 8) | (n >= 2 ? d[1] : 0));
            m_txRemain = total > 6 ? (uint16_t)(total - 6) : 0;
            m_txBs = 0; m_txBsCount = 0; m_txSt = 0;
            return true;                                         // the ECU answers with Flow Control
        }
        case 0x2:
            if (m_txRemain == 0) return true;                    // not following a First Frame we saw: plain behaviour
            m_txRemain = (uint16_t)(m_txRemain > 7 ? m_txRemain - 7 : 0);
            if (m_txRemain == 0) return true;                    // last frame: the reply follows
            if (m_txBs && ++m_txBsCount >= m_txBs) return true;  // block complete: the ECU sends another FC
            postDelayMs = (m_txSt >= 1 && m_txSt <= 0x7F) ? m_txSt : 0;
            return false;
        case 0x3:                                                // the client's own Flow Control
            m_rxBs = n >= 2 ? d[1] : 0; m_rxBsCount = 0;
            return true;
        default: return true;
    }
}

// Raw CAN (ATCAF0): one frame out exactly as typed, every matching frame in printed as received.
void ElmEngine::runCanRaw(const uint8_t *d, uint8_t n, uint8_t respCount) {
    ElmRawReq q = {};
    q.txId = m_hdrSet ? (uint16_t)(((m_hdr[1] & 0x07) << 8) | m_hdr[2]) : 0x7DF;
    m_functional = (q.txId == 0x7DF);
    q.data = d; q.len = n;
    const bool replyPossible = rawPlanTx(d, n, q.postDelayMs);
    q.wait = m_resp && replyPossible;
    q.timeoutMs = (uint32_t)m_st * 4U;
    q.maxFrames = respCount;
    if (m_filtSet)            { q.filtId = m_filtId; q.filtMask = m_filtMask; }
    else if (q.txId == 0x7DF) { q.filtId = 0x7E8; q.filtMask = 0x7F8; }
    else                      { q.filtId = (uint16_t)(q.txId + 8); q.filtMask = 0x7FF; }
    q.autoFc = m_cfc;
    q.fcId = (m_fcMode == 1) ? m_fcHdr : 0;
    if (m_fcMode == 0) q.fcData[0] = 0x30;                    // 30 00 00 (+ zero padding)
    else memcpy(q.fcData, m_fcData, m_fcLen);
    bool interrupted = false;
    const int r = m_bus.canRaw(m_bus.ctx, q, &ElmEngine::rawSink, this, &interrupted);
    if (r == -1) { m_busBusy++; line("BUS BUSY"); return; }
    if (r == -2) { m_errors++; line("CAN ERROR"); return; }
    if (interrupted) { if (r == 0) line("STOPPED"); return; }   // the client cut the listening short: just the prompt
    if (r == 0 && m_resp) {
        if (replyPossible) m_noData++;                        // a real timeout (not a mid-message frame)
        line("NO DATA");
    }
}

bool ElmEngine::vpwSink(const uint8_t *f, uint8_t n, void *ctx) {
    ElmEngine *self = static_cast<ElmEngine *>(ctx);
    if (n < 4) return false;
    if (f[2] == self->m_vpwHdrSrc) return false;                     // our own request (echo)
    const uint8_t rx = self->m_vpwRx ? self->m_vpwRx : self->m_vpwHdrSrc;
    if (f[1] != rx && f[1] != 0x6B) return false;                    // not addressed to the tester
    if (self->m_headers) {
        self->hexBytes(f, n, false);
        uint8_t crc = j1850Crc(f, n);
        self->hexBytes(&crc, 1, true);
    } else {
        self->hexBytes(f + 3, (size_t)(n - 3), false);
    }
    self->eol();
    self->m_vpwFrames++;
    return true;
}

int ElmEngine::runVpw(const uint8_t *d, uint8_t n, bool searching) {
    if (!m_bus.vpw) { if (!searching) line("BUS ERROR"); return -2; }
    uint8_t frame[3 + 7];
    if (m_hdrSet) memcpy(frame, m_hdr, 3);
    else { frame[0] = 0x68; frame[1] = 0x6A; frame[2] = 0xF1; }
    memcpy(frame + 3, d, n);
    m_vpwHdrSrc = frame[2];
    m_vpwFrames = 0;
    const int r = m_bus.vpw(m_bus.ctx, frame, (uint8_t)(3 + n), (uint32_t)m_st * 4U, &ElmEngine::vpwSink, this);
    if (r == -1) { m_busBusy++; line("BUS BUSY"); return -1; }
    if (r == -2) { if (!searching) { m_errors++; line("BUS ERROR"); } return -2; }
    if (r <= 0)  { if (!searching) { m_noData++; line("NO DATA"); } return 0; }
    return 1;
}
