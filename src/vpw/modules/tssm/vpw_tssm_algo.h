/**
 * ============================================================================
 * File      : src/vpw/modules/tssm/vpw_tssm_algo.h
 * Project   : ESP32-HD-EMU - Harley-Davidson Motorcycle / ECU Simulator
 * Author    : (c) Henzulea Daniel   License: GPL-3.0-or-later
 * ============================================================================
 * J1850-VPW TSSM (0CF140) SecurityAccess seed->key.
 *
 * Source   : MotoSys (JDiag) SafetyAlgorithmHARLEY.js -> algorithm_0006, e=1
 *            (table list_Algorithm_0006, the full 65536-entry seed->key map).
 * Verified : 3A39->F0B5, EAF3->600F, 61E0->6C42, 5FF0->708C  (4/4).
 *
 * The table (vpw_tssm_algo_data.h) is already OFFSET-RESOLVED (the JS boundary gaps
 * at 0x5555 and 0xAAAA and the broken `n+21846` zero-guard are baked out), so
 * the lookup is a direct index: key = TSSM_SEEDKEY_TABLE[seed].
 *
 * This is VPW-native: TSSM on VPW is the EMU_BCM slot (0CF140), but it does NOT
 * use the CAN BCM flat-table algorithm - it has its own table, kept here, fully
 * decoupled from the CAN engine.
 * ============================================================================
 */
#ifndef VPW_TSSM_ALGO_H
#define VPW_TSSM_ALGO_H
#include <stdint.h>

// Returns the 16-bit TSSM key for a 16-bit seed (big-endian on the wire: hi,lo).
uint16_t vpwTssmKeyForSeed(uint16_t seed);

#endif // VPW_TSSM_ALGO_H
