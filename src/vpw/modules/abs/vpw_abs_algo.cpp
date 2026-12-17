/**
 * Copyright (C) 2026 Henzulea Daniel. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file src/vpw/modules/abs/vpw_abs_algo.cpp
 * @brief J1850-VPW ABS (0CF128) seed -> key (see vpw_abs_algo.h). Direct index into the
 *        offset-resolved MotoSys algorithm_0004 (e=1, listA) table in vpw_abs_algo_data.h.
 */
#include "vpw_abs_algo.h"
#include "vpw_abs_algo_data.h"   // ABS_SEEDKEY_TABLE (65536 x uint16, PROGMEM, offset-resolved)
#include <pgmspace.h>

uint16_t vpwAbsKeyForSeed(uint16_t seed) {
    return (uint16_t)pgm_read_word(&ABS_SEEDKEY_TABLE[seed]);
}
