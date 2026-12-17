/**
 * ============================================================================
 * File      : src/vpw/modules/abs/vpw_abs_algo.h
 * Project   : ESP32-HD-EMU - Harley-Davidson Motorcycle / ECU Simulator
 * Author    : (c) Henzulea Daniel   License: GPL-3.0-or-later
 * ============================================================================
 * J1850-VPW ABS (0CF128) SecurityAccess seed->key.
 *
 * Source   : MotoSys (JDiag) SafetyAlgorithmHARLEY.js -> algorithm_0004, e=1
 *            (table listA_Algorithm_0004, the full 65536-entry seed->key map).
 * Verified : 3BA3->26F9, BA91->D9BC, 4680->53DE, 1CE6->7389, 5861->4123 (5/5).
 *
 * NOTE: the JS algorithm_0004() itself is BUGGED - its 3rd-region guard
 * 'if (n + 21846 >= 21845)' is always true, so every seed >= 43690 returns
 * 0x0000. The TABLE DATA is complete; only the lookup code is broken. The
 * table (vpw_abs_algo_data.h) is OFFSET-RESOLVED (wordIndex padding at
 * 21845/43690 baked out), so the lookup is a direct index:
 *     key = ABS_SEEDKEY_TABLE[seed].
 *
 * ABS on VPW is the EMU_ABS slot (0CF128). This is its own table, independent
 * of the CAN ABS arithmetic (algorithm_0003) and of VPW ECM/TSSM.
 * ============================================================================
 */
#ifndef VPW_ABS_ALGO_H
#define VPW_ABS_ALGO_H
#include <stdint.h>

// Returns the 16-bit VPW ABS key for a 16-bit seed (big-endian on the wire: hi,lo).
uint16_t vpwAbsKeyForSeed(uint16_t seed);

#endif // VPW_ABS_ALGO_H
