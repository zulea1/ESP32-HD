// Host test for the J1850 ECM map backup/restore (tester side) against an ECM simulator that follows the spec
// "J1850 VPW: ECM map read/write (tester <-> emulated ECM)". Every frame in both directions goes through the
// real pulse encoder (vpwPulseAt) and the real edge decoder (VpwEdgeDecoder) with timing jitter and glitches,
// so the long-frame PHY logic is exercised too.
//   g++ -std=c++17 -O1 -I. -I../../src/vpw/driver -I../../src/vpw/modules/ecm test_vpw_map.cpp (cont.)
//       ../../src/vpw/modules/ecm/vpw_ecm_map_core.cpp ../../src/vpw/modules/ecm/vpw_ecm_algo.cpp -o t && ./t
#include "vpw_longframe.h"
#include "vpw_ecm_map_core.h"
#include "vpw_ecm_algo.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <vector>
#include <deque>
#include <string>
#include <random>

static std::mt19937 rng(1234);
static int g_jitterUs = 12;
static bool g_glitches = true;
static uint64_t g_nowUs = 0;                 // virtual time
static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("  FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); g_fail++; } } while (0)

// ---------- PHY simulation: frame -> edges (jitter, glitches) -> decoder -> frame ----------
static uint64_t frameDurationUs(uint16_t n) {
    uint8_t crc = 0; uint64_t d = 0; uint8_t a; uint16_t us;
    for (uint32_t p = 0; p < vpwlPulseCount((uint16_t)(n + 1)); p++) { vpwPulseAt(nullptr, 0, crc, 0, a, us); (void)p; }
    // cheap upper bound is enough for the time model: average 96 us/bit
    d = 200 + (uint64_t)(n + 1) * 8 * 96;
    return d;
}
// Returns decoded bytes (msg + CRC) or empty on decoder failure.
static std::vector<uint8_t> wire(const uint8_t *msg, uint16_t n, bool corruptCrc = false) {
    uint8_t crc = vpwlCrc8(msg, n); if (corruptCrc) crc ^= 0x55;
    const uint32_t tpu = 80;
    static uint8_t buf[1100];
    VpwEdgeDecoder dec; dec.init(buf, sizeof(buf), tpu);
    std::uniform_int_distribution<int> J(-g_jitterUs, g_jitterUs);
    std::uniform_int_distribution<int> G(0, 400);
    uint64_t t = 1000 * tpu;                       // ticks
    int r = 0;
    // idle passive, then edges
    uint32_t P = vpwlPulseCount((uint16_t)(n + 1));
    for (uint32_t p = 0; p < P && r == 0; p++) {
        uint8_t a; uint16_t us; vpwPulseAt(msg, n, crc, p, a, us);
        int64_t et = (int64_t)t + (p ? J(rng) * (int)tpu : 0);
        r = dec.edge((uint32_t)et, a);
        if (r) break;
        if (g_glitches && G(rng) == 0) {           // a < 8 us spike in the middle of this pulse
            uint64_t gt = et + (us / 2) * tpu;
            dec.edge((uint32_t)gt, (uint8_t)!a);
            dec.edge((uint32_t)(gt + 3 * tpu), a);
        }
        t += (uint64_t)us * tpu;
    }
    // final edge back to passive after the last (active) pulse
    if (r == 0) r = dec.edge((uint32_t)(t + J(rng) * (int)tpu), 0);
    if (r == 0) r = dec.idle(50);
    if (r == 0) r = dec.idle(400);
    if (r <= 0) return {};
    std::vector<uint8_t> v(buf, buf + r);
    if (vpwlCrc8(v.data(), (uint16_t)(v.size() - 1)) != v.back()) return {};
    v.pop_back();
    return v;
}

// ---------- ECM simulator (spec section 7) ----------
struct Ecm {
    uint8_t img[0x2000]; bool haveMap = true; bool kernel = false; bool dirty = false; bool saved = false;
    uint8_t ecuVersion = 0xB0; uint8_t keyTable = 4; uint16_t seed = 0x1234; bool unlocked = false;
    int badSumOnce = -1;      // block index whose first write arrives "with a wrong sum" (simulated line error)
    int writes = 0, reads = 0, kernelFrames = 0;
    std::vector<std::string> log;
    std::deque<std::pair<uint64_t, std::vector<uint8_t>>> out;   // ready time, frame

    void reply(const uint8_t *in, std::initializer_list<uint8_t> body) {
        std::vector<uint8_t> f = { in[0], in[2], (uint8_t)(in[1] == 0xFE ? 0x10 : in[1]) };
        f.insert(f.end(), body);
        out.push_back({ g_nowUs + 1500, f });
    }
    void replyV(const uint8_t *in, const std::vector<uint8_t> &body) {
        std::vector<uint8_t> f = { in[0], in[2], (uint8_t)(in[1] == 0xFE ? 0x10 : in[1]) };
        f.insert(f.end(), body.begin(), body.end());
        out.push_back({ g_nowUs + 1500, f });
    }
    void frame(std::vector<uint8_t> in) {
        int L = (int)in.size(); if (L < 4) return;
        if (in[1] != 0x10 && in[1] != 0xFE) return;
        uint8_t m = in[3]; const uint8_t *pl = in.data() + 4;
        if (in[1] == 0xFE && m != 0x28) { if (m == 0x20) { kernel = false; save(); } return; }
        char b[16]; snprintf(b, sizeof(b), "%02X", m); log.push_back(b);
        switch (m) {
        case 0x28: reply(in.data(), { 0x68, pl[0] }); break;
        case 0x3C: {
            uint8_t pid = pl[0]; std::vector<uint8_t> r = { 0x7C, pid };
            const char *vin = "1HD1FCW114Y612345";
            if (pid == 0x0F) r.insert(r.end(), vin, vin + 6);
            else if (pid == 0x10) r.insert(r.end(), vin + 6, vin + 12);
            else if (pid == 0x11) r.insert(r.end(), vin + 12, vin + 17);
            else if (pid == 0x01) { const char *p = "32535-"; r.insert(r.end(), p, p + 6); }
            else if (pid == 0x02) { const char *p = "04A   "; r.insert(r.end(), p, p + 6); }
            else if (pid == 0x03) r.insert(r.end(), img + 0x12, img + 0x18);
            else if (pid == 0x04) r.insert(r.end(), img + 0x18, img + 0x1E);
            else if (pid == 0x0B) r.push_back(ecuVersion);
            else if (pid == 0x15) { r.push_back(0); r.push_back(1); }
            else { for (int i = 0; i < 6; i++) r.push_back(0); }
            replyV(in.data(), r); break;
        }
        case 0x27:
            if (pl[0] == 0x01) reply(in.data(), { 0x67, 0x01, (uint8_t)(seed >> 8), (uint8_t)seed });
            else {
                uint8_t s[2] = { (uint8_t)(seed >> 8), (uint8_t)seed }, k[2]; uint8_t kl;
                vpwEcmComputeSecurityKeyTable(keyTable, 0, s, 2, k, &kl);
                unlocked = (L >= 7 && pl[1] == k[0] && pl[2] == k[1]);
                reply(in.data(), { 0x67, 0x02, (uint8_t)(unlocked ? 0x34 : 0x35) });
            }
            break;
        case 0x34: if (!unlocked) { reply(in.data(), { 0x7F, 0x34, 0x33 }); break; } reply(in.data(), { 0x74, 0x00 }); break;
        case 0x36: {
            if (L - 4 < 6) { reply(in.data(), { 0x7F, 0x36, 0x12 }); break; }
            if (pl[0] & 0x80) {
                kernelFrames++;
                // the tester must send exactly the original frame (920 B, sum16 OK)
                bool ok = (L == 920);
                uint32_t s = 0; for (int i = 4; i < L - 2; i++) s += in[i];
                ok = ok && (uint16_t)s == (uint16_t)((in[L - 2] << 8) | in[L - 1]);
                if (ok) { kernel = true; reply(in.data(), { 0x76, 0x00, 0x73 }); } else reply(in.data(), { 0x7F, 0x36, 0x77 });
                break;
            }
            uint16_t size = (uint16_t)((pl[1] << 8) | pl[2]);
            uint32_t addr = ((uint32_t)pl[3] << 16) | ((uint32_t)pl[4] << 8) | pl[5];
            if (L < 4 + 6 + size + 2 || addr < 0x0F8000 || addr + size > 0x0FA000) { reply(in.data(), { 0x7F, 0x36, 0x31 }); break; }
            uint32_t s = 0; for (int i = 4; i < 10 + size; i++) s += in[i];
            uint16_t S = (uint16_t)((in[10 + size] << 8) | in[11 + size]);
            int blk = (int)((addr - 0x0F8000) >> 8);
            if (blk == badSumOnce) { badSumOnce = -1; S ^= 1; }
            if ((uint16_t)s != S) { reply(in.data(), { 0x7F, 0x36, 0x77 }); break; }
            memcpy(img + (addr - 0x0F8000), pl + 6, size); dirty = true; writes++;
            reply(in.data(), { 0x76, 0x00, 0x73 });
            break;
        }
        case 0x35: {
            if (L - 4 < 6) { kernel = false; save(); break; }
            uint16_t size = (uint16_t)((pl[1] << 8) | pl[2]); if (size > 0x100) size = 0x100;
            uint32_t addr = ((uint32_t)pl[3] << 16) | ((uint32_t)pl[4] << 8) | pl[5];
            if (!haveMap) { reply(in.data(), { 0x7F, 0x35, 0x22 }); break; }
            std::vector<uint8_t> r = { 0x36, 0x00, (uint8_t)(size >> 8), (uint8_t)size, pl[3], pl[4], pl[5] };
            r.insert(r.end(), img + (addr - 0x0F8000), img + (addr - 0x0F8000) + size);
            uint32_t s = 0; for (size_t i = 1; i < r.size(); i++) s += r[i];
            r.push_back((uint8_t)(s >> 8)); r.push_back((uint8_t)s);
            replyV(in.data(), r); reads++;
            break;
        }
        case 0x20: kernel = false; save(); break;
        default: break;
        }
    }
    void save() { if (dirty) { saved = true; dirty = false; } }
};

static Ecm *g_ecm = nullptr;
static int g_txFrames = 0, g_rxFrames = 0, g_phyErr = 0;

static bool ioTx(void *, const uint8_t *f, uint16_t n) {
    g_nowUs += frameDurationUs(n) + 300;
    std::vector<uint8_t> got = wire(f, n);
    g_txFrames++;
    if (got.size() != n || memcmp(got.data(), f, n) != 0) { g_phyErr++; return true; }   // lost on the wire
    g_ecm->frame(got);
    return true;
}
static int ioRx(void *, uint8_t *f, uint16_t max, uint32_t ms) {
    if (g_ecm->out.empty() || g_ecm->out.front().first > g_nowUs + (uint64_t)ms * 1000) { g_nowUs += (uint64_t)ms * 1000; return -1; }
    auto fr = g_ecm->out.front(); g_ecm->out.pop_front();
    if (fr.first > g_nowUs) g_nowUs = fr.first;
    g_nowUs += frameDurationUs((uint16_t)fr.second.size());
    std::vector<uint8_t> got = wire(fr.second.data(), (uint16_t)fr.second.size());
    if (got.size() != fr.second.size()) { g_phyErr++; return -2; }
    g_rxFrames++;
    uint16_t n = (uint16_t)(got.size() > max ? max : got.size());
    memcpy(f, got.data(), n);
    return n;
}
static uint32_t ioMs(void *) { return (uint32_t)(g_nowUs / 1000); }
static bool ioKey(void *, uint8_t t, const uint8_t s[2], uint8_t k[2]) { uint8_t kl; return vpwEcmComputeSecurityKeyTable(t, 0, s, 2, k, &kl); }
static const VpwMapIo IO = { ioTx, ioRx, ioMs, nullptr, ioKey, nullptr };

// ---------- test maps ----------
static void makeMap(uint8_t *m, uint8_t ver, uint32_t len, const char *cal, uint32_t seed) {
    memset(m, 0, 0x2000);
    std::mt19937 r(seed);
    for (uint32_t i = 0x20; i < len; i++) m[i] = (uint8_t)r();
    m[2] = 0; m[3] = 2; memset(m + 4, 0x20, 4); m[8] = ver; m[9] = 0;
    uint32_t end = 0x0F8000 + len - 1;
    m[0x0A] = 0; m[0x0B] = 0x0F; m[0x0C] = 0x80; m[0x0D] = 0;
    m[0x0E] = 0; m[0x0F] = (uint8_t)(end >> 16); m[0x10] = (uint8_t)(end >> 8); m[0x11] = (uint8_t)end;
    char c[13]; snprintf(c, sizeof(c), "%-12s", cal); memcpy(m + 0x12, c, 12);
    uint32_t s = 0; for (uint32_t i = 2; i < len; i++) s += m[i];
    uint16_t ck = (uint16_t)(-(int32_t)s);
    m[0] = (uint8_t)(ck >> 8); m[1] = (uint8_t)ck;
}

static void freshEcm(Ecm &e, uint8_t ver, uint32_t len, const char *cal, uint32_t seed) {
    e = Ecm(); e.ecuVersion = ver; makeMap(e.img, ver, len, cal, seed);
    // beyond the real map the ECM holds FF (spec: "zero or FF")
    for (uint32_t i = len; i < 0x2000; i++) e.img[i] = 0xFF;
    g_ecm = &e;
}

static bool backup(Ecm &e, uint8_t *file, VpwMapIdent &id, char *err) {
    bool k = false; uint8_t img[0x2000];
    bool ok = vpwMapConnect(IO, id, -1, k, err, 120) && vpwMapRead(IO, img, err, 120);
    if (k) vpwMapExit(IO);
    if (!ok) return false;
    uint16_t span; uint8_t ver;
    const char *why = vpwMapCheckImage(img, sizeof(img), span, ver);
    if (why[0]) { snprintf(err, 120, "%s", why); return false; }
    memset(file, 0, VPW_MAP_FILE_BYTES); memcpy(file, img, span);   // same as VpwEcmMap::streamFile
    (void)e; return true;
}

static bool restore(const uint8_t *file, VpwMapIdent &id, char *err, bool verify) {
    uint8_t img[0x2000]; memcpy(img, file, 0x2000);
    uint16_t span; uint8_t ver;
    const char *why = vpwMapCheckImage(img, 0x2000, span, ver);
    if (why[0]) { snprintf(err, 120, "%s", why); return false; }
    bool k = false;
    bool ok = vpwMapConnect(IO, id, ver, k, err, 120) && vpwMapWrite(IO, img, vpwMapBlocksFor(ver), err, 120);
    if (ok && verify) { uint8_t rb[0x2000]; ok = vpwMapRead(IO, rb, err, 120) && memcmp(rb, img, span) == 0; }
    if (k) vpwMapExit(IO);
    return ok;
}

int main() {
    char err[128];
    struct { uint8_t ver; uint32_t len; const char *cal; } maps[] = {
        { 0xB0, 0x1800, "13X8830947", },   // ECU 176, 6 KB
        { 0x9F, 0x1800, "13X8821159", },   // ECU 159, 6 KB
        { 0x2C, 0x2000, "13X8800044", },   // ECU 44, 8 KB
        { 0xCA, 0x2000, "13X8820202", },   // ECU 202, 8 KB
    };
    for (auto &m : maps) {
        printf("== EcuVersion %02X (%u bytes)\n", m.ver, (unsigned)m.len);
        Ecm e; freshEcm(e, m.ver, m.len, m.cal, m.ver);
        static uint8_t file[VPW_MAP_FILE_BYTES]; VpwMapIdent id;
        uint64_t t0 = g_nowUs;
        bool ok = backup(e, file, id, err);
        CHECK(ok, "backup: %s", err);
        CHECK(memcmp(file, e.img, m.len) == 0, "backup image differs");
        bool zeros = true; for (uint32_t i = m.len; i < VPW_MAP_FILE_BYTES; i++) if (file[i]) zeros = false;
        CHECK(zeros, "file tail not zero");
        CHECK(id.ecuVersion == m.ver && strcmp(id.vin, "1HD1FCW114Y612345") == 0, "ident %02X %s", id.ecuVersion, id.vin);
        CHECK(e.reads == 32 && e.kernelFrames == 1 && !e.kernel, "reads=%d kernel=%d", e.reads, e.kernelFrames);
        printf("   backup OK  (%.1f s simulated, cal '%s', VIN %s)\n", (g_nowUs - t0) / 1e6, id.cal, id.vin);

        // restore a different map of the same version into a fresh ECM
        Ecm e2; freshEcm(e2, m.ver, m.len, m.cal, 999);
        uint8_t nf[VPW_MAP_FILE_BYTES]; memset(nf, 0, sizeof(nf)); makeMap(nf, m.ver, m.len, "TUNED", 4242);
        e2.badSumOnce = 3;
        t0 = g_nowUs;
        ok = restore(nf, id, err, true);
        CHECK(ok, "restore: %s", err);
        CHECK(memcmp(e2.img, nf, m.len) == 0, "ECM image after restore differs");
        CHECK(e2.writes == vpwMapBlocksFor(m.ver), "writes=%d", e2.writes);
        CHECK(e2.saved && !e2.kernel, "saved=%d kernel=%d", e2.saved, e2.kernel);
        printf("   restore+verify OK  (%d blocks, one block resent after 7F 36 77, %.1f s simulated)\n", e2.writes, (g_nowUs - t0) / 1e6);
    }

    printf("== negative cases\n");
    {   // wrong EcuVersion: refused before SecurityAccess / kernel
        Ecm e; freshEcm(e, 0xB0, 0x1800, "X", 1);
        uint8_t nf[0x2000]; makeMap(nf, 0x2C, 0x2000, "Y", 2);
        VpwMapIdent id; bool ok = restore(nf, id, err, false);
        CHECK(!ok && strstr(err, "EcuVersion"), "wrong version not refused: %s", err);
        bool any27 = false; for (auto &l : e.log) if (l == "27" || l == "34") any27 = true;
        CHECK(!any27 && e.kernelFrames == 0 && e.writes == 0, "ECM saw 27/34/kernel/writes");
        printf("   wrong EcuVersion refused: %s\n", err);
    }
    {   // damaged file
        uint8_t nf[0x2000]; makeMap(nf, 0xB0, 0x1800, "Y", 2); nf[0x100] ^= 1;
        uint16_t sp; uint8_t v; const char *why = vpwMapCheckImage(nf, sizeof(nf), sp, v);
        CHECK(why[0] != 0, "bad checksum accepted");
        printf("   damaged file refused: %s\n", why);
    }
    {   // "Old" key table ECM
        Ecm e; freshEcm(e, 0x2C, 0x2000, "OLD", 5); e.keyTable = 3; e.seed = 0xBEEF;
        static uint8_t file[VPW_MAP_FILE_BYTES]; VpwMapIdent id;
        bool ok = backup(e, file, id, err);
        CHECK(ok && id.keyTable == 3, "old-table ECM: %s (table %d)", err, id.keyTable);
        printf("   ECM with key table 3 unlocked after the table-4 reject\n");
    }
    {   // no map in the ECM
        Ecm e; freshEcm(e, 0xB0, 0x1800, "X", 1); e.haveMap = false;
        static uint8_t file[VPW_MAP_FILE_BYTES]; VpwMapIdent id;
        bool ok = backup(e, file, id, err);
        CHECK(!ok && strstr(err, "7F 35 22"), "no-map: %s", err);
        CHECK(!e.kernel, "kernel left running");
        printf("   ECM without map: %s\n", err);
    }
    {   // no ECM at all
        Ecm e; freshEcm(e, 0xB0, 0x1800, "X", 1);
        struct Dead { static bool tx(void *, const uint8_t *, uint16_t) { return true; } };
        VpwMapIo dead = IO; dead.tx = Dead::tx;
        VpwMapIdent id; bool k = false;
        bool ok = vpwMapConnect(dead, id, -1, k, err, 120);
        CHECK(!ok && strstr(err, "28 00"), "no ECM: %s", err);
        printf("   no ECM: %s\n", err);
    }
    printf("== PHY: frames %d TX / %d RX through the edge decoder, %d lost (jitter +-%d us, random <8 us glitches)\n",
           g_txFrames, g_rxFrames, g_phyErr, g_jitterUs);
    {   // decoder alone: 920-byte kernel frame and 268-byte block at +-20 us jitter
        g_jitterUs = 15; int bad = 0;   // per edge: pulse widths vary +-30 us, the J1850 tolerance edge (short <= 96 us)
        std::vector<uint8_t> big(920); for (auto &b : big) b = (uint8_t)rng();
        for (int i = 0; i < 200; i++) { auto v = wire(big.data(), 920); if (v != big) bad++; }
        std::vector<uint8_t> blk(268); for (auto &b : blk) b = (uint8_t)rng();
        for (int i = 0; i < 200; i++) { auto v = wire(blk.data(), 268); if (v != blk) bad++; }
        CHECK(bad == 0, "%d of 400 long frames lost at +-15 us", bad);
        uint8_t c[5] = { 1, 2, 3, 4, 5 }; auto v = wire(c, 5, true);
        CHECK(v.empty(), "corrupted CRC accepted");
        printf("   400 long frames (920 B and 268 B) at +-15 us edge jitter: %d lost; bad CRC rejected\n", bad);
    }
    printf(g_fail ? "\n%d CHECK(S) FAILED\n" : "\nALL TESTS PASSED\n", g_fail);
    return g_fail ? 1 : 0;
}
