/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_ecm_map_core.cpp
 * @brief J1850 ECM map backup/restore protocol engine (tester side). See vpw_ecm_map_core.h.
 */
#include "vpw_ecm_map_core.h"
#include "vpw_ecm_map_kernel.h"
#include <string.h>
#include <stdio.h>

#define HDR_PRIO   0x6C
#define ECM_ADDR   0x10
#define TOOL_ADDR  0xF0
#define FUNC_ADDR  0xFE

#define T_SHORT_MS   300     // ordinary request -> reply
#define T_KERNEL_MS  3000    // kernel frame (920 B on the wire ~0.7 s) -> 76 00 73
#define T_READ_MS    2000    // 35 upload request -> 268-byte block (~0.2 s on the wire)
#define T_WRITE_MS   4000    // 36 block -> 76 00 73 (the kernel may erase on the first block)

static void setErr(char *err, size_t n, const char *fmt, int a = 0, int b = 0) {
    if (err && n) snprintf(err, n, fmt, a, b);
}

static void prog(const VpwMapIo &io, const char *phase, int pct) { if (io.progress) io.progress(io.ctx, phase, pct); }

static uint16_t sum16(const uint8_t *d, uint16_t n) { uint32_t s = 0; for (uint16_t i = 0; i < n; i++) s += d[i]; return (uint16_t)s; }

static bool txFunc(const VpwMapIo &io, uint8_t mode, uint8_t b = 0, bool hasB = false) {
    uint8_t f[5] = { HDR_PRIO, FUNC_ADDR, TOOL_ADDR, mode, b };
    return io.tx(io.ctx, f, hasB ? 5 : 4);
}

static bool fromEcm(const uint8_t *f, int n) { return n >= 4 && f[1] == TOOL_ADDR && f[2] == ECM_ADDR; }

/**
 * Wait for the ECM's reply to `mode`. Returns 1 positive (f/n hold the frame), -1 negative (7F mode nrc; *nrc set),
 * 0 timeout. Other frames (other modules, stray traffic) are skipped.
 */
static int waitReply(const VpwMapIo &io, uint8_t wantMode, uint8_t reqMode, uint8_t *f, uint16_t fmax, int &n,
                     uint32_t timeoutMs, uint8_t *nrc) {
    const uint32_t t0 = io.ms(io.ctx);
    for (;;) {
        uint32_t el = io.ms(io.ctx) - t0;
        if (el >= timeoutMs) return 0;
        n = io.rx(io.ctx, f, fmax, timeoutMs - el);
        if (n < 0) continue;
        if (!fromEcm(f, n)) continue;
        if (f[3] == wantMode) return 1;
        if (f[3] == 0x7F && n >= 5 && f[4] == reqMode) { if (nrc) *nrc = (n >= 6) ? f[5] : 0; return -1; }
    }
}

/** Physical request 6C 10 F0 mode payload.. ; positive reply = mode|0x40. resp gets the bytes after the mode. */
static int req(const VpwMapIo &io, uint8_t mode, const uint8_t *pl, uint8_t plen, uint8_t *resp, uint8_t rmax,
               uint8_t &rlen, uint8_t *nrc = nullptr, uint8_t tries = 3) {
    uint8_t f[16] = { HDR_PRIO, ECM_ADDR, TOOL_ADDR, mode };
    if (plen > 10) plen = 10;
    if (plen) memcpy(f + 4, pl, plen);
    uint8_t in[32]; int n = 0;
    int r = 0;
    for (uint8_t t = 0; t < tries; t++) {
        if (!io.tx(io.ctx, f, (uint16_t)(4 + plen))) continue;
        r = waitReply(io, (uint8_t)(mode | 0x40), mode, in, sizeof(in), n, T_SHORT_MS, nrc);
        if (r != 0) break;
    }
    if (r == 1) {
        rlen = (uint8_t)((n - 4) > rmax ? rmax : (n - 4));
        if (resp && rlen) memcpy(resp, in + 4, rlen);
    }
    return r;
}

/** 3C pid -> 7C pid data..; copies up to `want` data bytes (pid stripped) to out. */
static bool readPid(const VpwMapIo &io, uint8_t pid, uint8_t *out, uint8_t want, uint8_t &got) {
    uint8_t r[16]; uint8_t rl = 0;
    got = 0;
    if (req(io, 0x3C, &pid, 1, r, sizeof(r), rl) != 1 || rl < 1 || r[0] != pid) return false;
    got = (uint8_t)((rl - 1) > want ? want : (rl - 1));
    if (out && got) memcpy(out, r + 1, got);
    return true;
}

static void asciiCopy(char *dst, size_t dmax, const uint8_t *src, uint8_t n) {
    size_t k = 0;
    for (uint8_t i = 0; i < n && k + 1 < dmax; i++) dst[k++] = (src[i] >= 0x20 && src[i] < 0x7F) ? (char)src[i] : '.';
    dst[k] = 0;
    while (k > 0 && (dst[k - 1] == ' ' || dst[k - 1] == '.')) dst[--k] = 0;   // trailing padding
}

uint8_t vpwMapBlocksFor(uint8_t v) { return (v == 0x9F || v == 0xAB || v == 0xB0) ? 0x18 : 0x20; }

const char *vpwMapCheckImage(const uint8_t *img, uint32_t len, uint16_t &span, uint8_t &version) {
    span = 0; version = 0;
    if (!img || len < 0x20) return "file shorter than the 32-byte map header";
    const uint32_t start = ((uint32_t)img[0x0A] << 24) | ((uint32_t)img[0x0B] << 16) | ((uint32_t)img[0x0C] << 8) | img[0x0D];
    const uint32_t end   = ((uint32_t)img[0x0E] << 24) | ((uint32_t)img[0x0F] << 16) | ((uint32_t)img[0x10] << 8) | img[0x11];
    if (img[2] != 0x00 || img[3] != 0x02) return "header type is not 00 02 (not a J1850 map image)";
    if (start != VPW_MAP_BASE) return "map start is not 0F8000";
    if (end != 0x0F97FF && end != 0x0F9FFF) return "map end is neither 0F97FF (6 KB) nor 0F9FFF (8 KB)";
    const uint32_t l = end - start + 1;
    if (len < l) return "file shorter than the map length in its header";
    uint16_t s = sum16(img + 2, (uint16_t)(l - 2));
    uint16_t stored = (uint16_t)((img[0] << 8) | img[1]);
    if ((uint16_t)(stored + s) != 0) return "map checksum wrong (file damaged?)";
    span = (uint16_t)l; version = img[8];
    return "";
}

bool vpwMapConnect(const VpwMapIo &io, VpwMapIdent &id, int expectVersion, bool &kernelStarted, char *err, size_t errLen) {
    memset(&id, 0, sizeof(id));
    kernelStarted = false;
    uint8_t r[16]; uint8_t rl = 0; uint8_t nrc = 0;
    uint8_t buf[20]; uint8_t got = 0;

    // 1. functional start: 6C FE F0 28 00 -> 6C F0 10 68 00
    prog(io, "Connecting (28 00)", 1);
    {
        uint8_t f[5] = { HDR_PRIO, FUNC_ADDR, TOOL_ADDR, 0x28, 0x00 };
        uint8_t in[32]; int n = 0; int ok = 0;
        for (int t = 0; t < 3 && ok != 1; t++) {
            if (!io.tx(io.ctx, f, 5)) continue;
            ok = waitReply(io, 0x68, 0x28, in, sizeof(in), n, T_SHORT_MS, &nrc);
        }
        if (ok != 1) { setErr(err, errLen, "ECM did not answer 28 00 (no ECM on J1850, or wiring)"); return false; }
    }

    // 2-6. identification (VIN, P/N, calibration ID, 07/08, EcuVersion)
    prog(io, "Reading identification", 3);
    uint8_t vin[17] = {0}; uint8_t vl = 0;
    if (readPid(io, 0x0F, vin, 6, got)) vl += got;
    if (readPid(io, 0x10, vin + vl, 6, got)) vl += got;
    if (readPid(io, 0x11, vin + vl, 5, got)) vl += got;
    asciiCopy(id.vin, sizeof(id.vin), vin, vl);
    uint8_t pn[12] = {0}; uint8_t pl = 0;
    if (readPid(io, 0x01, pn, 6, got)) pl += got;
    if (readPid(io, 0x02, pn + pl, 6, got)) pl += got;
    asciiCopy(id.pn, sizeof(id.pn), pn, pl);
    uint8_t cal[12] = {0}; uint8_t cl = 0;
    if (readPid(io, 0x03, cal, 6, got)) cl += got;
    if (readPid(io, 0x04, cal + cl, 6, got)) cl += got;
    asciiCopy(id.cal, sizeof(id.cal), cal, cl);
    readPid(io, 0x07, buf, 6, got);
    readPid(io, 0x08, buf, 6, got);
    if (!readPid(io, 0x0B, buf, 1, got) || got < 1) { setErr(err, errLen, "ECM did not return its EcuVersion (3C 0B)"); return false; }
    id.ecuVersion = buf[0]; id.haveVersion = true;
    if (expectVersion >= 0 && expectVersion < 0x100 && id.ecuVersion != (uint8_t)expectVersion) {
        setErr(err, errLen, "map is for EcuVersion %02X but this ECM is %02X - not written", expectVersion, id.ecuVersion);
        return false;
    }

    // 7. seed
    prog(io, "Security access (27 01)", 5);
    uint8_t s1 = 0x01;
    int q = req(io, 0x27, &s1, 1, r, sizeof(r), rl, &nrc);
    if (q != 1 || rl < 3 || r[0] != 0x01) {
        if (q == -1) setErr(err, errLen, "ECM refused the seed request (27 01, NRC %02X)", nrc);
        else         setErr(err, errLen, "ECM did not answer the seed request (27 01)");
        return false;
    }
    uint8_t seed[2] = { r[1], r[2] };
    id.seed = (uint16_t)((seed[0] << 8) | seed[1]);

    // 8. 3C 15 / 3C 16 (the original tool reads them between seed and key)
    readPid(io, 0x15, buf, 6, got);
    readPid(io, 0x16, buf, 6, got);

    // 9. key: table 4 ("New") first, then table 3 ("Old") on a reject - same order as VpwHandler::unlockVpw()
    bool unlocked = (seed[0] == 0 && seed[1] == 0);     // zero seed = already unlocked
    const uint8_t tables[2] = { 4, 3 };
    for (int ti = 0; ti < 2 && !unlocked; ti++) {
        uint8_t key[2] = { 0, 0 };
        if (!io.key || !io.key(io.ctx, tables[ti], seed, key)) continue;
        uint8_t kp[3] = { 0x02, key[0], key[1] };
        q = req(io, 0x27, kp, 3, r, sizeof(r), rl, &nrc, 1);
        if (q == 1 && rl >= 2 && r[0] == 0x02 && r[1] == 0x34) { unlocked = true; id.keyTable = tables[ti]; }
        else if (q == 1 && rl >= 2 && r[0] == 0x02 && r[1] != 0x34) continue;      // explicit reject -> next table
        else if (q == 0) break;                                                    // no answer: stop
    }
    if (!unlocked) { setErr(err, errLen, "SecurityAccess refused (key not accepted, seed %04X)", id.seed); return false; }

    // 11. two functional tester-present frames, no replies
    prog(io, "Kernel download (34/36)", 7);
    txFunc(io, 0x3F);
    txFunc(io, 0x3F);

    // 12. 34 00 03 8C 00 00 90 -> 74 00
    const uint8_t rq[6] = { 0x00, 0x03, 0x8C, 0x00, 0x00, 0x90 };
    q = req(io, 0x34, rq, 6, r, sizeof(r), rl, &nrc);
    if (q != 1) {
        if (q == -1) setErr(err, errLen, "ECM refused the download request (34, NRC %02X)", nrc);
        else         setErr(err, errLen, "ECM did not answer the download request (34)");
        return false;
    }

    // 13. the 920-byte kernel frame -> 76 00 73
    {
        uint8_t in[32]; int n = 0; int ok = 0;
        for (int t = 0; t < 2 && ok == 0; t++) {
            if (!io.tx(io.ctx, VPW_ECM_KERNEL_FRAME, VPW_ECM_KERNEL_FRAME_LEN)) continue;
            kernelStarted = true;
            ok = waitReply(io, 0x76, 0x36, in, sizeof(in), n, T_KERNEL_MS, &nrc);
        }
        if (ok != 1) {
            if (ok == -1) setErr(err, errLen, "ECM refused the kernel (36, NRC %02X)", nrc);
            else          setErr(err, errLen, "ECM did not confirm the kernel download (no 76)");
            return false;
        }
    }
    prog(io, "Kernel running", 10);
    return true;
}

bool vpwMapRead(const VpwMapIo &io, uint8_t *img, char *err, size_t errLen) {
    static uint8_t in[300];
    for (uint8_t b = 0; b < VPW_MAP_READ_BLOCKS; b++) {
        char ph[40]; snprintf(ph, sizeof(ph), "Reading block %u/%u", (unsigned)(b + 1), (unsigned)VPW_MAP_READ_BLOCKS);
        prog(io, ph, 10 + (b * 85) / VPW_MAP_READ_BLOCKS);
        bool got = false; uint8_t lastNrc = 0; bool neg = false;
        for (int t = 0; t < 3 && !got; t++) {
            txFunc(io, 0x3F);
            const uint8_t f[10] = { HDR_PRIO, ECM_ADDR, TOOL_ADDR, 0x35, 0x20, 0x01, 0x00, 0x0F, (uint8_t)(0x80 + b), 0x00 };
            if (!io.tx(io.ctx, f, sizeof(f))) continue;
            const uint32_t t0 = io.ms(io.ctx);
            for (;;) {
                uint32_t el = io.ms(io.ctx) - t0;
                if (el >= T_READ_MS) break;
                int n = io.rx(io.ctx, in, sizeof(in), T_READ_MS - el);
                if (n < 0 || !fromEcm(in, n)) continue;
                if (in[3] == 0x7F && n >= 5 && in[4] == 0x35) { neg = true; lastNrc = n >= 6 ? in[5] : 0; break; }
                if (in[3] != 0x36 || n < 268) continue;
                if (in[7] != 0x0F || in[8] != (uint8_t)(0x80 + b) || in[9] != 0x00) continue;   // another block
                uint16_t s = sum16(in + 4, 262);
                if (s != (uint16_t)((in[266] << 8) | in[267])) break;                            // bad sum: retry
                memcpy(img + (uint32_t)b * VPW_MAP_BLOCK, in + 10, VPW_MAP_BLOCK);
                got = true;
                break;
            }
            if (neg) break;
        }
        if (!got) {
            if (neg) setErr(err, errLen, "ECM refused block %d (7F 35 %02X)", b, lastNrc);
            else     setErr(err, errLen, "block %d not received (or wrong sum) after 3 tries", b);
            return false;
        }
    }
    prog(io, "Read complete", 95);
    return true;
}

bool vpwMapWrite(const VpwMapIo &io, const uint8_t *img, uint8_t nBlocks, char *err, size_t errLen) {
    static uint8_t f[268];
    for (uint8_t b = 0; b < nBlocks; b++) {
        char ph[40]; snprintf(ph, sizeof(ph), "Writing block %u/%u", (unsigned)(b + 1), (unsigned)nBlocks);
        prog(io, ph, 10 + (b * 80) / nBlocks);
        f[0] = HDR_PRIO; f[1] = ECM_ADDR; f[2] = TOOL_ADDR; f[3] = 0x36;
        f[4] = 0x00; f[5] = 0x01; f[6] = 0x00; f[7] = 0x0F; f[8] = (uint8_t)(0x80 + b); f[9] = 0x00;
        memcpy(f + 10, img + (uint32_t)b * VPW_MAP_BLOCK, VPW_MAP_BLOCK);
        uint16_t s = sum16(f + 4, 262);
        f[266] = (uint8_t)(s >> 8); f[267] = (uint8_t)s;

        txFunc(io, 0x3F);
        int ok = 0; uint8_t nrc = 0;
        for (int t = 0; t < 2 && ok != 1; t++) {
            // A block is sent again only when the ECM said its sum was wrong (7F 36 77 = nothing written).
            if (!io.tx(io.ctx, f, sizeof(f))) { ok = 0; continue; }
            uint8_t in[32]; int n = 0;
            ok = waitReply(io, 0x76, 0x36, in, sizeof(in), n, T_WRITE_MS, &nrc);
            if (ok == 1 && !(n >= 6 && (in[5] == 0x73 || in[5] == 0x86))) { ok = -1; nrc = n >= 6 ? in[5] : 0; }
            if (ok == -1 && nrc != 0x77) break;
            if (ok == 0) break;
        }
        if (ok != 1) {
            if (ok == -1) setErr(err, errLen, "ECM refused block %d (7F 36 %02X) - repeat the restore", b, nrc);
            else          setErr(err, errLen, "no answer to block %d - repeat the restore", b);
            return false;
        }
    }
    prog(io, "Write complete", 90);
    return true;
}

void vpwMapExit(const VpwMapIo &io) {
    txFunc(io, 0x3F);
    const uint8_t f[5] = { HDR_PRIO, ECM_ADDR, TOOL_ADDR, 0x35, 0x52 };
    io.tx(io.ctx, f, 5);
    txFunc(io, 0x20);
}
