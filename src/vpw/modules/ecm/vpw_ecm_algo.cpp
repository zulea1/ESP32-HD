/**
 * Copyright (C) 2026 Henzulea Daniel. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file src/vpw/modules/ecm/vpw_ecm_algo.cpp
 * @brief J1850-VPW EFI/ECM seed -> key (tables 4/3, no XOR). OEM "New"/"Old" variants
 *        g_iSecur_0001_New / _Old. Fully independent of the CAN ECM tables (2/1).
 */
#include "vpw_ecm_algo.h"
#include "vpw_ecm_algo_data.h"      // ECM_SEEDKEY_TABLE4 (New) + ECM_SEEDKEY_TABLE3 (Old)
#include <pgmspace.h>

// Word offset into a table for a 16-bit seed (two padding entries at the 21845 / 43690 boundaries).
static inline uint32_t ecmWordIndex(uint16_t n) {
    if (n >= 21845u) return (uint32_t)((uint32_t)(n - 21845u) >= 21845u ? ((uint32_t)n + 2u) : ((uint32_t)n + 1u));
    return (uint32_t)n;
}

bool vpwEcmComputeSecurityKeyTable(uint8_t table, const uint8_t flag,
                                const uint8_t *seed, uint8_t seed_len,
                                uint8_t *key, uint8_t *key_len) {
    if (key_len) *key_len = 0;
    if (!seed || !key || !key_len || seed_len < 2) return false;
    const uint16_t n = (uint16_t)(((uint16_t)seed[0] << 8) | (uint16_t)seed[1]);
    const uint32_t wordIdx = ecmWordIndex(n);
    uint16_t key16;
    if (table == 3) { if (wordIdx >= ECM_SEEDKEY_TABLE3_LEN) return false; key16 = pgm_read_word(&ECM_SEEDKEY_TABLE3[wordIdx]); }
    else            { if (wordIdx >= ECM_SEEDKEY_TABLE4_LEN) return false; key16 = pgm_read_word(&ECM_SEEDKEY_TABLE4[wordIdx]); } // default = table 4 (New)
    key[0] = (uint8_t)(key16 >> 8);
    key[1] = (uint8_t)((key16 & 0xFF) ^ (uint8_t)(flag & 0x4A));   // VPW callers pass flag 0 -> no XOR
    *key_len = 2;
    return true;
}

bool vpwEcmKeyMatchesTable(const uint8_t *seed, uint8_t seed_len, uint8_t flag,
                           const uint8_t *key, uint8_t key_len,
                           uint8_t *matchKeyOut, uint8_t *matchTableOut) {
    (void)flag;                              // VPW EFI applies no XOR
    if (!seed || !key || key_len != 2) return false;
    static const uint8_t order[2] = { 4, 3 };
    for (uint8_t i = 0; i < 2; i++) {
        uint8_t calc[2]; uint8_t clen = 0;
        if (!vpwEcmComputeSecurityKeyTable(order[i], 0x00, seed, seed_len, calc, &clen)) continue;
        if (clen == 2 && calc[0] == key[0] && calc[1] == key[1]) {
            if (matchKeyOut)   { matchKeyOut[0] = calc[0]; matchKeyOut[1] = calc[1]; }
            if (matchTableOut) *matchTableOut = order[i];
            return true;
        }
    }
    return false;
}
