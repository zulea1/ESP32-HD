/**
 * Copyright (C) 2026 Henzulea Daniel. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file src/vpw/modules/tssm/vpw_tssm_algo.cpp
 * @brief J1850-VPW TSSM (0CF140) seed -> key (see vpw_tssm_algo.h). Direct index into the
 *        offset-resolved MotoSys algorithm_0006 (e=1) table in vpw_tssm_algo_data.h.
 */
#include "vpw_tssm_algo.h"
#include "vpw_tssm_algo_data.h"   // TSSM_SEEDKEY_TABLE (65536 x uint16, PROGMEM, offset-resolved)
#include <pgmspace.h>

uint16_t vpwTssmKeyForSeed(uint16_t seed) {
    return (uint16_t)pgm_read_word(&TSSM_SEEDKEY_TABLE[seed]);
}
