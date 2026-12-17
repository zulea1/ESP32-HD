/**
 * ============================================================================
 * File      : src/common/can_adapters.cpp
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2)
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * Version   : see FIRMWARE_VERSION_STR / FIRMWARE_BUILD_NUM_STR in src/common/config.h
 * ============================================================================
 * GVRET and SLCAN protocol engines (see can_adapters.h).
 * ============================================================================
 */
#include "can_adapters.h"

#include <stdio.h>
#include <string.h>

// =============================================================================================
// GVRET (binary). Every command starts with 0xF1 and a command byte; multi-byte values are
// little-endian. Layouts follow ESP32RET / A0RET gvret_comm.cpp and SavvyCAN gvretserial.cpp.
// =============================================================================================
void GvretEngine::reset() {
    m_state = IDLE; m_step = 0; m_skip = 0; m_listenOnly = false;
    m_txFrames = 0; m_txRefused = 0;
}

void GvretEngine::command(uint8_t c) {
    uint8_t b[20];
    b[0] = 0xF1; b[1] = c;
    m_state = IDLE; m_step = 0;
    switch (c) {
    case 0:  m_state = FRAME; break;                        // client -> bus frame
    case 11: m_state = ECHO; break;                         // same layout, echoed back instead of sent
    case 1: {                                               // time sync
        const uint32_t now = m_bus.micros(m_bus.ctx);
        b[2] = (uint8_t)now; b[3] = (uint8_t)(now >> 8); b[4] = (uint8_t)(now >> 16); b[5] = (uint8_t)(now >> 24);
        put(b, 6);
        break;
    }
    case 2:  b[2] = 0; b[3] = 0; put(b, 4); break;          // digital inputs: none
    case 3:  memset(b + 2, 0, 15); put(b, 17); break;       // analog inputs: none (7 x 2 bytes + checksum)
    case 4: case 8: case 10: m_state = SKIP; m_skip = 1; break;   // set outputs / single wire / system type: ignored
    case 5:  m_state = SETUP; break;                        // CAN bus setup: 2 x 4 bytes
    case 14: m_state = SKIP; m_skip = 12; break;            // extended buses setup: ignored
    case 6: {                                               // CAN bus parameters: bus 0 on, bus 1 absent
        const uint32_t br = m_bus.bitrate(m_bus.ctx);
        b[2] = (uint8_t)(1 | (m_listenOnly ? 0x10 : 0));
        b[3] = (uint8_t)br; b[4] = (uint8_t)(br >> 8); b[5] = (uint8_t)(br >> 16); b[6] = (uint8_t)(br >> 24);
        memset(b + 7, 0, 5);
        put(b, 12);
        break;
    }
    case 7:  b[2] = (uint8_t)(618 & 0xFF); b[3] = (uint8_t)(618 >> 8); b[4] = 0x20; b[5] = 0; b[6] = 0; b[7] = 0; put(b, 8); break;   // device info
    case 9:  b[2] = 0xDE; b[3] = 0xAD; put(b, 4); break;    // keepalive / validation
    case 12: b[2] = 1; put(b, 3); break;                    // number of buses
    case 13: memset(b + 2, 0, 15); put(b, 17); break;       // extended buses: none
    default: break;                                         // unknown (CAN FD, ...): ignored
    }
}

void GvretEngine::feed(const uint8_t *data, size_t n) {
    for (size_t i = 0; i < n; i++) {
        const uint8_t c = data[i];
        switch (m_state) {
        case IDLE:
            if (c == 0xF1) m_state = COMMAND;               // 0xE7 (binary mode on) and anything else: nothing to do
            break;
        case COMMAND:
            command(c);
            break;
        case SKIP:
            if (--m_skip == 0) m_state = IDLE;
            break;
        case SETUP:                                         // word 0 = bus 0, word 1 = bus 1 (absent)
            if ((m_step & 3) == 0) m_word = 0;
            m_word |= (uint32_t)c << (8 * (m_step & 3));
            if (m_step == 3 && (m_word & 0x80000000UL)) m_listenOnly = (m_word & 0x20000000UL) != 0;   // the bit rate is not changed
            if (++m_step >= 8) m_state = IDLE;
            break;
        case FRAME:
        case ECHO:
            if (m_step < 4) {
                if (m_step == 0) m_word = 0;
                m_word |= (uint32_t)c << (8 * m_step);
            } else if (m_step == 4) {
                m_frameBus = c & 3;
            } else if (m_step == 5) {
                m_frameLen = c & 0x0F;
                if (m_frameLen > 8) m_frameLen = 8;
            } else if (m_step < 6 + m_frameLen) {
                m_data[m_step - 6] = c;
            } else {                                        // the trailing checksum byte (not checked, as in the reference)
                const bool ext = (m_word & 0x80000000UL) != 0;
                const uint32_t id = m_word & 0x1FFFFFFFUL;
                if (m_state == ECHO) {
                    onFrame(id, ext, false, m_data, m_frameLen);
                } else if (m_frameBus == 0 && !m_listenOnly && m_bus.tx(m_bus.ctx, id, ext, false, m_data, m_frameLen)) {
                    m_txFrames++;
                } else {
                    m_txRefused++;
                }
                m_state = IDLE;
                break;
            }
            m_step++;
            break;
        }
    }
}

bool GvretEngine::onFrame(uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t dlc) {
    if (rtr) return false;
    if (dlc > 8) dlc = 8;
    uint8_t b[20];
    const uint32_t now = m_bus.micros(m_bus.ctx);
    if (ext) id |= 0x80000000UL;
    b[0] = 0xF1; b[1] = 0;
    b[2] = (uint8_t)now; b[3] = (uint8_t)(now >> 8); b[4] = (uint8_t)(now >> 16); b[5] = (uint8_t)(now >> 24);
    b[6] = (uint8_t)id;  b[7] = (uint8_t)(id >> 8);  b[8] = (uint8_t)(id >> 16);  b[9] = (uint8_t)(id >> 24);
    b[10] = dlc;                                            // length + (bus 0 << 4)
    memcpy(b + 11, data, dlc);
    b[11 + dlc] = 0;                                        // checksum placeholder, as in the reference
    put(b, (size_t)12 + dlc);
    return true;
}

// =============================================================================================
// SLCAN / LAWICEL (ASCII). Commands end with CR; the answer is CR (OK) or BEL (error).
// =============================================================================================
void SlcanEngine::reset() {
    m_len = 0; m_overflow = false; m_open = false; m_listenOnly = false; m_timestamp = false;
    m_txFrames = 0; m_txRefused = 0;
}

void SlcanEngine::feed(const uint8_t *data, size_t n) {
    for (size_t i = 0; i < n; i++) {
        const char c = (char)data[i];
        if (c == '\r') { exec(); continue; }
        if (c == '\n') continue;
        if (m_len >= sizeof(m_line) - 1) { m_overflow = true; continue; }
        m_line[m_len++] = c;
    }
}

static int hexNib(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

void SlcanEngine::exec() {
    m_line[m_len] = '\0';
    const size_t len = m_len;
    const bool overflow = m_overflow;
    m_len = 0; m_overflow = false;
    if (overflow) { err(); return; }
    if (len == 0) { ok(); return; }                         // clients send bare CRs to resynchronise
    const char *a = m_line + 1;
    switch (m_line[0]) {
    case 'S': {                                             // bit rate: only the one the firmware runs at
        static const uint32_t rates[9] = { 10000, 20000, 50000, 100000, 125000, 250000, 500000, 800000, 1000000 };
        if (m_open || len != 2 || a[0] < '0' || a[0] > '8' || rates[a[0] - '0'] != m_bus.bitrate(m_bus.ctx)) { err(); return; }
        ok(); return;
    }
    case 'O': m_open = true; m_listenOnly = false; ok(); return;
    case 'L': m_open = true; m_listenOnly = true;  ok(); return;
    case 'C': m_open = false; ok(); return;
    case 'Z': if (len != 2 || (a[0] != '0' && a[0] != '1')) { err(); return; } m_timestamp = (a[0] == '1'); ok(); return;
    case 'F': out("F00\r", 4); return;                      // status flags: none
    case 'V': out("V1013\r", 6); return;
    case 'v': out("v0107\r", 6); return;
    case 'N': out("NHD21\r", 6); return;
    case 'M': case 'm': case 'X': ok(); return;             // acceptance code / mask, auto poll: accepted, no effect
    case 't': case 'T': case 'r': case 'R': {
        const bool ext = (m_line[0] == 'T' || m_line[0] == 'R');
        const bool rtr = (m_line[0] == 'r' || m_line[0] == 'R');
        const size_t idLen = ext ? 8 : 3;
        if (len < 1 + idLen + 1) { err(); return; }
        uint32_t id = 0;
        for (size_t i = 0; i < idLen; i++) { const int v = hexNib(a[i]); if (v < 0) { err(); return; } id = (id << 4) | (uint32_t)v; }
        const int dlc = a[idLen] - '0';
        if (dlc < 0 || dlc > 8 || id > (ext ? 0x1FFFFFFFUL : 0x7FFUL)) { err(); return; }
        uint8_t d[8] = {0};
        const char *p = a + idLen + 1;
        if (!rtr) {
            if (len != 1 + idLen + 1 + (size_t)dlc * 2) { err(); return; }
            for (int i = 0; i < dlc; i++) {
                const int h = hexNib(p[2 * i]), l = hexNib(p[2 * i + 1]);
                if (h < 0 || l < 0) { err(); return; }
                d[i] = (uint8_t)((h << 4) | l);
            }
        } else if (len != 1 + idLen + 1) { err(); return; }
        if (!m_open || m_listenOnly || !m_bus.tx(m_bus.ctx, id, ext, rtr, d, (uint8_t)dlc)) { m_txRefused++; err(); return; }
        m_txFrames++;
        out(ext ? "Z\r" : "z\r", 2);
        return;
    }
    default: err(); return;
    }
}

bool SlcanEngine::onFrame(uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t dlc) {
    if (!m_open) return false;
    if (dlc > 8) dlc = 8;
    char b[40];
    int k = ext ? snprintf(b, sizeof(b), "%c%08lX%u", rtr ? 'R' : 'T', (unsigned long)(id & 0x1FFFFFFFUL), (unsigned)dlc)
                : snprintf(b, sizeof(b), "%c%03lX%u", rtr ? 'r' : 't', (unsigned long)(id & 0x7FFUL), (unsigned)dlc);
    if (!rtr) for (uint8_t i = 0; i < dlc; i++) k += snprintf(b + k, sizeof(b) - (size_t)k, "%02X", data[i]);
    if (m_timestamp) k += snprintf(b + k, sizeof(b) - (size_t)k, "%04X", (unsigned)((m_bus.micros(m_bus.ctx) / 1000UL) % 60000UL));
    b[k++] = '\r';
    out(b, (size_t)k);
    return true;
}
