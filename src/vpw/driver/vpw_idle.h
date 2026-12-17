/**
 * ============================================================================
 * File      : src/vpw/driver/vpw_idle.h
 * Project   : ESP32-HD-EMU - Harley-Davidson Motorcycle / ECU Simulator
 * Author    : (c) Henzulea Daniel   License: GPL-3.0-or-later
 * ============================================================================
 * J1850-VPW EFI/ECM "Idle speed adjustment" special-function codec.
 *
 * OBDSTAR reads the current idle via 3C0C (byte 2) and writes a new one via
 * 3B0C. The byte<->rpm mapping is NOT linear: it is the exact piecewise
 * formula from EN_DIAG.lib ExpressTable[9425A0F6000A/B]:
 *
 *   x1 == 0x00                      -> 1000
 *   x1  < 0x80                      -> 1000 + (x1/5)*40 + step(x1 % 5)
 *   x1 == 0x83                      -> 0
 *   0x83 < x1 <= 0xFF               ->        ((x1-0x83)/5)*40 + step((x1-0x83) % 5)
 *   (0x80,0x81,0x82 are undefined)   with step(): {0:+0,1:+10,2:+20,3:+24,4:+32}
 *
 * The data-stream "Idle speed - required" item (2A11 byte 2) is a DIFFERENT
 * representation (rpm/8), so both are derived from the one stored idle byte.
 * ============================================================================
 */
#ifndef VPW_IDLE_H
#define VPW_IDLE_H
#include <stdint.h>

static inline int vpwIdleStep(uint8_t r) {
    switch (r % 5) { case 0: return 0; case 1: return 10; case 2: return 20; case 3: return 24; default: return 32; }
}
// Decode the stored idle byte (3C0C byte 2) to rpm, exactly as OBDSTAR does.
static inline int vpwIdleByteToRpm(uint8_t x1) {
    if (x1 == 0x00) return 1000;
    if (x1 < 0x80)  return 1000 + (x1 / 5) * 40 + vpwIdleStep(x1);
    if (x1 == 0x83) return 0;
    if (x1 > 0x83)  return ((x1 - 0x83) / 5) * 40 + vpwIdleStep((uint8_t)(x1 - 0x83));
    return 1000;   // 0x80..0x82 undefined -> treat as 1000
}
// Inverse: pick the byte whose decoded rpm is closest to the target (encoding is
// non-monotonic, so search). Prefers the >=1000 branch for >=1000 rpm.
static inline uint8_t vpwIdleRpmToByte(int rpm) {
    uint8_t best = 0; int bestErr = 1 << 30;
    for (int x = 0; x <= 0xFF; x++) {
        if (x >= 0x80 && x <= 0x82) continue;           // undefined region
        int y = vpwIdleByteToRpm((uint8_t)x);
        int e = (y > rpm) ? (y - rpm) : (rpm - y);
        if (e < bestErr) { bestErr = e; best = (uint8_t)x; }
    }
    return best;
}

#endif // VPW_IDLE_H
