/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file ecm_flash.h
 * @brief ECM calibration-map BACKUP and RESTORE over CAN/UDS (0x7E0/0x7E8) - the original protocol, without the dongle.
 *
 * Implements the CAN map protocol specification (S12X ECMs, ECU versions >= 256; every frame of the real reference capture
 * is reproduced by the reference tester the spec comes with). Procedure in short:
 *   ROM phase  : 10 03, identify (22 F1F5/F1EA/F1F4/F1EC/F1E8...), 27 01 seed / 27 02 key (tested ECM key algorithm)
 *   program    : 34 + 36 download of the flash program ("stub", ecm_flash_stubs.h) into the ECM RAM
 *   BACKUP     : 256 x  07 35 00 00 00 7F HH 00  -> 265-byte reply (75 00 00 00 7F HH 00 + 256 data + sum16)
 *                file = flash[7F:4000 .. 7F:A000] = 24576 B (pages 0x40..0x9F)
 *   RESTORE    : 07 34 00 NN 00 7F 40 00 (erase) then NN x (36 SS + 256 bytes), NN = span/256 (0x28 or 0x40)
 *   after      : the program ends with 03 7F 00 00 and the ECM resets; then 10 03 / 27 / 2E F1E8 <original value>.
 * The bare-metal program is NOT a UDS stack: it needs exact 00 padding, Flow Control "30 00 00" and ignores everything
 * else, so this engine uses its own small ISO-TP on top of the raw 0x7E8 frame queue (UdsHandler::rawCaptureBegin).
 */
#pragma once
#include <Arduino.h>

static const uint16_t ECM_MAP_PAGE       = 256;       // bytes per read page / write block
static const uint32_t ECM_MAP_FILE_BYTES = 24576;     // backup file = 96 pages (7F:4000 .. 7F:9FFF)
static const uint16_t ECM_MAP_MAX_SPAN   = 0x4000;    // largest map the ECM holds (restore image <= 16 KB)

/** Output sink of the backup: called with each run of file bytes in order. Return false to stop writing to the client. */
typedef bool (*EcmFlashSink)(const uint8_t *data, uint16_t len, void *ctx);

class EcmFlash {
public:
    /** Backup phase 1: ROM session + SecurityAccess + flash program download. Call BEFORE the HTTP headers so a failure can be
     *  reported as JSON. On success the ECM runs the flash program and the caller MUST call backupStream() right away. */
    static bool backupPrepare(char *msg, size_t msgLen);

    /** Backup phase 2: reads the 256 pages and streams the 24576-byte file to `sink` (exactly ECM_MAP_FILE_BYTES unless a
     *  page fails - then the stream stops short). `desc` (optional) is written as an ASCII label ("CSR Download" + text) into the
     *  unused tail of the file when `withId` is set and that area is blank. Ends the ECM program (page FF) and starts the
     *  background "restore F1E8" task. Returns true when the whole file was produced. */
    static bool backupStream(EcmFlashSink sink, void *ctx, const char *desc, bool withId);

    /** Restore: takes ownership of `img` (heap, `span` bytes at least; freed by the task). Verifies the image, then runs the whole
     *  procedure in a background task (progress via statusJson). Returns false and fills msg when it could not start. */
    static bool restoreStart(uint8_t *img, uint16_t imgLen, bool prelude, bool force, char *msg, size_t msgLen);

    /** Header/checksum check of a map image (spec section 8). Returns "" when OK, else the problem. `span` out when OK. */
    static const char *checkImage(const uint8_t *img, uint16_t len, uint16_t &span, uint16_t &version);

    static bool isRunning();
    /** JSON snapshot: {"ok","running","done","op","phase","pct","message","ecu_version","nrc"} written to buf. */
    static void statusJson(char *buf, size_t bufLen);
};
