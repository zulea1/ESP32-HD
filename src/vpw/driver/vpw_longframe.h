/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_longframe.h
 * @brief Hardware-free J1850-VPW helpers for LONG frames (well past the 12-byte J1850 limit), used by the ECM map
 *        backup/restore (vpw_ecm_map.cpp): the original kernel download is a 920-byte frame (TX) and every map block the
 *        ECM returns is a 268-byte frame (RX). Kept free of ESP-IDF so tools/host_test_vpw_map can run it on a PC.
 *
 *  - vpwPulseAt(): the n-th pulse (level, duration in us) of a frame: pulse 0 = SOF, pulse 1.. = data bits MSB first,
 *    alternating passive/active exactly like VpwPhy::send(). The RMT "simple encoder" turns these into symbols on the
 *    fly, so a 921-byte frame needs no 15 KB symbol buffer.
 *  - VpwEdgeDecoder: rebuilds frames from a stream of captured edges (timestamp + logical level after the edge), as
 *    delivered by the MCPWM capture ISR. Timing per the map spec: SOF >= 163 us, short/long threshold 96 us,
 *    EOD = passive >= 200 us, glitches < 8 us ignored (an edge pair closer than that cancels out).
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

#define VPWL_SOF_US        200
#define VPWL_SHORT_US      64
#define VPWL_LONG_US       128
#define VPWL_EOF_TX_US     20      // trailing passive half-symbol after a long frame (idle level continues anyway);
                                    // kept short so "TX done" fires right after the last edge (see VpwPhy::sendLong)
#define VPWL_SOF_MIN_US    163
#define VPWL_SOF_MAX_US    300
#define VPWL_TH_US         96
#define VPWL_EOD_MIN_US    200
#define VPWL_GLITCH_US     8

static inline uint8_t vpwlCrc8(const uint8_t *d, uint16_t n, uint8_t crc = 0xFF, bool final = true) {
    for (uint16_t i = 0; i < n; i++) {
        crc ^= d[i];
        for (uint8_t b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x1D) : (uint8_t)(crc << 1);
    }
    return final ? (uint8_t)(crc ^ 0xFF) : crc;
}

/** Byte `i` of a frame stored as `n` message bytes + 1 CRC byte. */
static inline uint8_t vpwlByte(const uint8_t *msg, uint16_t n, uint8_t crc, uint32_t i) { return i < n ? msg[i] : crc; }

/** Number of pulses of a frame with `nBytes` bytes on the wire (message + CRC): SOF + 8 per byte. Always odd. */
static inline uint32_t vpwlPulseCount(uint16_t nBytes) { return 1u + 8u * nBytes; }

/** Pulse p (0 = SOF) of the frame msg[0..n-1] + crc. active: 1 = bus active. */
static inline void vpwPulseAt(const uint8_t *msg, uint16_t n, uint8_t crc, uint32_t p, uint8_t &active, uint16_t &us) {
    if (p == 0) { active = 1; us = VPWL_SOF_US; return; }
    uint32_t bitIndex = p - 1;
    uint8_t  byte = vpwlByte(msg, n, crc, bitIndex >> 3);
    uint8_t  bit  = (uint8_t)((byte >> (7 - (bitIndex & 7))) & 1);
    active = (uint8_t)(bitIndex & 1);                               // data bit 0 is passive, then alternate
    if (active) us = bit ? VPWL_SHORT_US : VPWL_LONG_US;            // active : 1 = short, 0 = long
    else        us = bit ? VPWL_LONG_US  : VPWL_SHORT_US;           // passive: 1 = long,  0 = short
}

/**
 * Edge-stream frame decoder. Timestamps are in "ticks" (tpu ticks per microsecond, e.g. 80 for the 80 MHz MCPWM
 * capture timer); differences are taken modulo 2^32 so the counter may wrap. edge() / idle() return:
 *   > 0  a frame completed: that many bytes (message + CRC, CRC NOT checked here) are in buf;
 *     0  nothing yet;
 *    -2  a malformed frame was dropped (odd bit count, overflow, ...).
 * The caller must copy buf out before feeding the next edge.
 */
struct VpwEdgeDecoder {
    uint8_t  *buf = nullptr;
    uint16_t  max = 0;
    uint32_t  tpu = 1;

    uint8_t   state = 0;          // 0 idle, 1 inside an active pulse (SOF candidate), 2 data
    uint32_t  tPrev = 0;
    uint8_t   lvlPrev = 0;        // logical level after the last committed edge (1 = active)
    uint8_t   cur = 0, bits = 0;
    uint16_t  nb = 0;
    bool      ovf = false;
    bool      havePend = false;
    uint32_t  tPend = 0;
    uint8_t   lvlPend = 0;

    void init(uint8_t *b, uint16_t m, uint32_t ticksPerUs) { buf = b; max = m; tpu = ticksPerUs ? ticksPerUs : 1; reset(); }
    void reset() { state = 0; havePend = false; nb = 0; bits = 0; cur = 0; ovf = false; lvlPrev = 0; }

    int edge(uint32_t t, uint8_t lvlAfter) {
        if (havePend) {
            if ((uint32_t)(t - tPend) < (uint32_t)VPWL_GLITCH_US * tpu) { havePend = false; return 0; }  // glitch pair
            int r = commit(tPend, lvlPend);
            tPend = t; lvlPend = lvlAfter;
            return r;
        }
        havePend = true; tPend = t; lvlPend = lvlAfter;
        return 0;
    }

    /** Call while waiting with the time elapsed since the last captured edge, in microseconds. */
    int idle(uint32_t usSinceLastEdge) {
        int r = 0;
        if (havePend && usSinceLastEdge >= VPWL_GLITCH_US) { havePend = false; r = commit(tPend, lvlPend); if (r) return r; }
        if (!havePend && state == 2 && lvlPrev == 0 && usSinceLastEdge >= VPWL_EOD_MIN_US) { state = 0; return finish(); }
        if (!havePend && state == 1 && usSinceLastEdge >= VPWL_SOF_MAX_US) state = 0;   // bus held active: not a frame
        return r;
    }

private:
    int finish() {
        if (ovf || bits != 0 || nb < 2) return -2;
        return nb;
    }
    void startData(uint32_t t) { state = 2; nb = 0; bits = 0; cur = 0; ovf = false; tPrev = t; lvlPrev = 0; }

    int commit(uint32_t t, uint8_t l) {
        const uint32_t d = t - tPrev;
        switch (state) {
        case 0:
            if (l) { state = 1; tPrev = t; lvlPrev = 1; }
            return 0;
        case 1:
            if (!l && d >= (uint32_t)VPWL_SOF_MIN_US * tpu && d <= (uint32_t)VPWL_SOF_MAX_US * tpu) { startData(t); return 0; }
            state = l ? 1 : 0; tPrev = t; lvlPrev = l;
            return 0;
        default: {
            if (lvlPrev == 0 && d >= (uint32_t)VPWL_EOD_MIN_US * tpu) {          // end of data, this edge starts something new
                int r = finish();
                if (l) { state = 1; tPrev = t; lvlPrev = 1; } else state = 0;
                return r;
            }
            if (lvlPrev == 1 && d >= (uint32_t)VPWL_SOF_MIN_US * tpu) {          // active far too long: not data
                state = l ? 1 : 0; tPrev = t; lvlPrev = l;
                return -2;
            }
            const bool isLong = d > (uint32_t)VPWL_TH_US * tpu;
            const uint8_t bit = lvlPrev ? (isLong ? 0 : 1) : (isLong ? 1 : 0);
            cur = (uint8_t)((cur << 1) | bit);
            if (++bits == 8) { if (nb < max) buf[nb++] = cur; else ovf = true; cur = 0; bits = 0; }
            tPrev = t; lvlPrev = l;
            return 0;
        }
        }
    }
};
