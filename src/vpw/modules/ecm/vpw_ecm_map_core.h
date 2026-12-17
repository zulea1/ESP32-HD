/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_ecm_map_core.h
 * @brief J1850-VPW ECM calibration-map BACKUP / RESTORE, tester side (what the original J1850 tool does).
 *        Protocol derived from the original J1850 tool firmware.
 *
 * Hardware-free: all bus access goes through VpwMapIo, so the same code runs on the ESP32 (vpw_ecm_map.cpp, frames
 * through VpwPhy::sendLong / recvLong) and on a PC against an ECM simulator (tools/host_test_vpw_map).
 *
 * Sequence (all requests 6C 10 F0 .., all replies 6C F0 10 .., "func" = 6C FE F0 ..):
 *   func 28 00 -> 68 00 | 3C 0F/10/11 (VIN) 01/02 (P/N) 03/04 (cal ID) 07/08 0B (EcuVersion) | 27 01 seed |
 *   3C 15/16 | 27 02 key -> 67 02 34 | func 3F x2 | 34 00 03 8C 00 00 90 -> 74 00 | kernel frame (920 B) -> 76 00 73
 *   BACKUP : 32 x ( func 3F ; 35 20 01 00 0F 8n 00 -> 36 00 01 00 0F 8n 00 <256> S1 S0  (268 B, one frame) )
 *   RESTORE: N  x ( func 3F ; 36 00 01 00 0F 8n 00 <256> S1 S0 -> 76 00 73 )   N = 0x18 or 0x20 by EcuVersion
 *   end    : func 3F ; 35 52 ; func 20  (no replies)
 *   S = 16-bit sum of the bytes from the 00 after 36 up to the last data byte.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

static const uint32_t VPW_MAP_BASE        = 0x0F8000;
static const uint16_t VPW_MAP_BLOCK       = 256;
static const uint8_t  VPW_MAP_READ_BLOCKS = 0x20;        // the original tool always reads 32 blocks (8 KB)
static const uint16_t VPW_MAP_IMG_MAX     = 0x2000;      // biggest J1850 map (8 KB)
static const uint32_t VPW_MAP_FILE_BYTES  = 24576;       // backup file: image, then zeros

struct VpwMapIo {
    bool     (*tx)(void *ctx, const uint8_t *frame, uint16_t len);                    // header + mode + data (no CRC)
    int      (*rx)(void *ctx, uint8_t *frame, uint16_t max, uint32_t timeoutMs);      // len (no CRC) or < 0
    uint32_t (*ms)(void *ctx);
    void     (*progress)(void *ctx, const char *phase, int pct);                      // may be null
    bool     (*key)(void *ctx, uint8_t table, const uint8_t seed[2], uint8_t key[2]); // ECM seed -> key
    void     *ctx;
};

struct VpwMapIdent {
    char     vin[18];
    char     pn[13];
    char     cal[13];
    uint8_t  ecuVersion;
    bool     haveVersion;
    uint16_t seed;
    uint8_t  keyTable;
};

/** Number of blocks the original tool writes for this EcuVersion: 0x18 for 9F/AB/B0 (6 KB maps), else 0x20 (8 KB). */
uint8_t vpwMapBlocksFor(uint8_t ecuVersion);

/** Check a map image (section "map format"): checksum, type 00 02, start 0F8000, end 0F97FF / 0F9FFF.
 *  Returns "" when OK (span/version filled), else a short English reason. */
const char *vpwMapCheckImage(const uint8_t *img, uint32_t len, uint16_t &span, uint8_t &version);

/** Identification + SecurityAccess + kernel download. expectVersion < 0x100: refuse (before any security/kernel
 *  step) when the ECM's EcuVersion differs. On failure err holds the reason and the ECM is left in its normal
 *  program unless `kernelStarted` came back true (then call vpwMapExit). */
bool vpwMapConnect(const VpwMapIo &io, VpwMapIdent &id, int expectVersion, bool &kernelStarted, char *err, size_t errLen);

/** Read the 32 blocks (0F8000..0F9FFF) into img[0..8191]. */
bool vpwMapRead(const VpwMapIo &io, uint8_t *img, char *err, size_t errLen);

/** Write nBlocks blocks from img (img must hold nBlocks*256 bytes). */
bool vpwMapWrite(const VpwMapIo &io, const uint8_t *img, uint8_t nBlocks, char *err, size_t errLen);

/** Leave the kernel: func 3F, 35 52, func 20 (no replies expected). */
void vpwMapExit(const VpwMapIo &io);
