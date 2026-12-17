/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_ecm_map.h
 * @brief ECM calibration-map BACKUP and RESTORE over J1850-VPW (the original J1850 procedure, without the dongle).
 *        Runs as a background task (the VPW bus is reserved for the whole job); the protocol itself is in
 *        vpw_ecm_map_core.*, the long-frame PHY in VpwPhy::sendLong / recvLong.
 *
 * Web API (web_server.cpp):
 *   POST /api/vpw/ecm/map/backup                 start a backup (reads 32 blocks = 0F8000..0F9FFF)
 *   GET  /api/vpw/ecm/map/file                   the 24576-byte backup file (image, then zeros) once a backup is done
 *   POST /api/vpw/ecm/map/restore?size=N[&verify=1]   multipart: the map file (first 8192 bytes are used)
 *   GET  /api/vpw/ecm/map/status                 progress / outcome / ECM identification
 */
#pragma once
#include <Arduino.h>

typedef bool (*VpwMapSink)(const uint8_t *data, uint16_t len, void *ctx);

class VpwEcmMap {
public:
    static bool startBackup(char *msg, size_t msgLen);
    /** Takes ownership of img (heap, malloc'd, at least 8192 bytes, zero beyond the file). */
    static bool startRestore(uint8_t *img, uint32_t imgLen, bool verify, char *msg, size_t msgLen);
    static bool isRunning();
    static bool fileReady();
    /** Streams the backup file (VPW_MAP_FILE_BYTES) to sink. False if there is no completed backup. */
    static bool streamFile(VpwMapSink sink, void *ctx);
    /** Suggested download name, e.g. "ecm_j1850_13X8830947_<vin6>.bin". */
    static void fileName(char *out, size_t n);
    static void statusJson(char *buf, size_t n);
};
