/**
 * Copyright (C) 2026 Henzulea Daniel. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file src/vpw/modules/ecm/vpw_ecm_algo.h
 * @brief J1850-VPW EFI/ECM (0CF110) SecurityAccess (0x27) seed -> key. Uses ONLY the OEM "New"/"Old"
 *        variants securityTable4 / securityTable3 (findTableSecurity_4/_3) and applies NO low-byte XOR.
 *        A DIFFERENT vehicle than the CAN ECM (which has its own tables 2/1 under src/can/modules/ecm).
 *        Tables live in vpw_ecm_algo_data.h (this folder). key = table[wordIndex(seed)].
 */
#pragma once
#include <stdint.h>

// Compute the VPW EFI key from an explicit table (4 = 'New', 3 = 'Old'). flag is accepted for signature
// compatibility; VPW EFI applies no XOR (callers pass flag 0).
bool vpwEcmComputeSecurityKeyTable(uint8_t table, const uint8_t flag,
                                const uint8_t *seed, uint8_t seed_len,
                                uint8_t *key, uint8_t *key_len);

// Does `key` match the VPW EFI tables (4 then 3, no XOR) for this seed? Writes the matching 2-byte key
// + its table number. The CAN tables 2/1 are never consulted here.
bool vpwEcmKeyMatchesTable(const uint8_t *seed, uint8_t seed_len, uint8_t flag,
                           const uint8_t *key, uint8_t key_len,
                           uint8_t *matchKeyOut, uint8_t *matchTableOut);
