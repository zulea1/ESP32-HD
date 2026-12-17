// PC test for the ELM327 interpreter (src/common/elm_engine.cpp) with a simulated CAN ECM and a
// simulated J1850-VPW ECM. Build & run:
//   g++ -std=c++17 -Wall -Wextra -I../../src/common test_elm.cpp ../../src/common/elm_engine.cpp -o test_elm && ./test_elm
#include "elm_engine.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static std::string g_out;
static int g_fail = 0, g_pass = 0;
static int g_canBusy = 0;           // 1 -> CAN reports bus busy
static bool g_canPresent = true, g_vpwPresent = true;
static uint8_t g_pref = 6;
static std::vector<std::string> g_vpwTx;   // frames the engine sent on VPW (hex)
static uint16_t g_lastCanTx = 0;

static void wr(const char *s, size_t n, void *) { g_out.append(s, n); }

static int can(void *, uint16_t tx, const uint8_t *req, uint8_t n, uint32_t, uint8_t *resp, uint16_t max,
               uint16_t *len, uint16_t *rx) {
    g_lastCanTx = tx;
    if (g_canBusy) return -1;
    if (!g_canPresent) return 0;
    std::vector<uint8_t> r;
    if (n == 2 && req[0] == 0x01 && req[1] == 0x00) r = {0x41, 0x00, 0xBE, 0x3E, 0xB8, 0x11};
    else if (n == 2 && req[0] == 0x01 && req[1] == 0x0C) r = {0x41, 0x0C, 0x0F, 0xA0};
    else if (n == 2 && req[0] == 0x09 && req[1] == 0x02) {
        r = {0x49, 0x02, 0x01};
        const char *vin = "1HD1KHM10GB123456";
        for (const char *p = vin; *p; ++p) r.push_back((uint8_t)*p);
    } else if (n == 1 && req[0] == 0x03) r = {0x43, 0x00};
    else r = {0x7F, req[0], 0x11};
    *len = (uint16_t)(r.size() < max ? r.size() : max);
    memcpy(resp, r.data(), *len);
    *rx = (tx == 0x7DF) ? 0x7E8 : (uint16_t)(tx + 8);
    return 1;
}

static int vpw(void *, const uint8_t *f, uint8_t n, uint32_t, bool (*sink)(const uint8_t *, uint8_t, void *), void *ctx) {
    char h[64] = {0};
    for (uint8_t i = 0; i < n; i++) sprintf(h + 2 * i, "%02X", f[i]);
    g_vpwTx.push_back(h);
    if (!g_vpwPresent) return 0;
    int acc = 0;
    // own echo first (must be ignored)
    if (sink(f, n, ctx)) acc++;
    if (f[3] == 0x01 && f[4] == 0x00) {
        uint8_t r[] = {0x48, 0x6B, 0x10, 0x41, 0x00, 0xBE, 0x3E, 0xB8, 0x11};
        if (sink(r, sizeof(r), ctx)) acc++;
    } else if (f[1] == 0x10) {      // physical to ECM
        uint8_t r[] = {0x6C, 0xF1, 0x10, (uint8_t)(f[3] | 0x40), f[4]};
        if (sink(r, sizeof(r), ctx)) acc++;
        uint8_t other[] = {0x6C, 0x40, 0x28, 0x41, 0x00};   // traffic for someone else: ignored
        if (sink(other, sizeof(other), ctx)) acc++;
    }
    return acc;
}

// Raw CAN (ATCAF0) simulator: records what was sent and plays back scripted frames.
static bool g_rawOn = false;
static std::vector<std::string> g_rawTx;     // "ID:DATA wait=.. max=.. filt=..../.... fc=.. fcid=... fcdata=.."
struct RawFrame { uint16_t id; std::vector<uint8_t> d; };
static std::vector<RawFrame> g_rawRx;
static void canRawMode(void *, bool on) { g_rawOn = on; }
static std::vector<uint32_t> g_rawWin;      // windows the engine asked for after each frame
static bool g_haveVolt = true; static int g_voltBus = -1;
static bool voltage(void *, bool mayUseBus, float *v) { g_voltBus = mayUseBus; if (!g_haveVolt) return false; *v = 12.44f; return true; }
static int g_rawIntAfter = -1;              // >= 0: the client "types a character" after this many frames
static int canRaw(void *, const ElmRawReq &q, uint32_t (*sink)(uint16_t, const uint8_t *, uint8_t, void *), void *ctx, bool *interrupted) {
    char h[160]; int k = sprintf(h, "%03X:", q.txId);
    for (uint8_t i = 0; i < q.len; i++) k += sprintf(h + k, "%02X", q.data[i]);
    k += sprintf(h + k, " wait=%d max=%u tmo=%u filt=%03X/%03X fc=%d fcid=%03X fcdata=", q.wait, q.maxFrames, (unsigned)q.timeoutMs, q.filtId, q.filtMask, q.autoFc, q.fcId);
    for (int i = 0; i < 8; i++) k += sprintf(h + k, "%02X", q.fcData[i]);
    g_rawTx.push_back(h);
    if (!g_rawOn) return -2;
    if (g_canBusy) return -1;
    if (!q.wait) return 0;
    int n = 0;
    if (g_rawIntAfter == 0) { *interrupted = true; return 0; }
    for (auto &f : g_rawRx) {
        if (((f.id ^ q.filtId) & q.filtMask) != 0) continue;
        const uint32_t w = sink(f.id, f.d.data(), (uint8_t)f.d.size(), ctx); n++;
        if (g_rawIntAfter > 0 && n >= g_rawIntAfter) { *interrupted = true; break; }
        g_rawWin.push_back(w);
        if (w == 0 || (q.maxFrames && n >= q.maxFrames)) break;
    }
    return n;
}

// ATMA simulator: plays back the scripted frames that match the filter, then the client "types".
static std::string g_monFilt;
static int canMonitor(void *, uint16_t filtId, uint16_t filtMask, uint32_t (*sink)(uint16_t, const uint8_t *, uint8_t, void *), void *ctx) {
    char h[32]; sprintf(h, "%03X/%03X", filtId, filtMask); g_monFilt = h;
    if (!g_rawOn) return -2;
    if (g_canBusy) return -1;
    int n = 0;
    for (auto &f : g_rawRx) {
        if (((f.id ^ filtId) & filtMask) != 0) continue;
        sink(f.id, f.d.data(), (uint8_t)f.d.size(), ctx); n++;
    }
    return n;
}

static uint8_t pref(void *) { return g_pref; }

static ElmEngine E;
static std::string send(const char *cmd) {
    g_out.clear();
    E.feed((const uint8_t *)cmd, strlen(cmd));
    return g_out;
}
static std::string esc(const std::string &s) {
    std::string o;
    for (char c : s) { if (c == '\r') o += "\\r"; else if (c == '\n') o += "\\n"; else o += c; }
    return o;
}
static void expect(const char *cmd, const char *want) {
    std::string got = send(cmd);
    if (got == want) { g_pass++; return; }
    g_fail++;
    printf("FAIL %-14s\n  want: %s\n  got : %s\n", esc(cmd).c_str(), esc(want).c_str(), esc(got).c_str());
}

int main() {
    ElmBus bus = {can, vpw, canRawMode, canRaw, canMonitor, voltage, pref, nullptr};
    E.begin(bus, wr, nullptr);

    expect("ATZ\r", "ATZ\r\rELM327 v1.5\r\r>");
    expect("ATE0\r", "ATE0\rOK\r\r>");
    expect("ATL0\r", "OK\r\r>");
    expect("ATI\r", "ELM327 v1.5\r\r>");
    expect("AT@1\r", "ESP32-HD ELM327 over TCP\r\r>");
    expect("at sp 0\r", "OK\r\r>");
    expect("ATDP\r", "AUTO\r\r>");
    expect("ATRV\r", "12.4V\r\r>");
    g_haveVolt = false;
    expect("ATRV\r", "?\r\r>");
    g_haveVolt = true;
    expect("ATMA\r", "CAN ERROR\r\r>");   // monitoring needs raw CAN (the simulator is not in raw mode yet)
    expect("ATSP3\r", "?\r\r>");
    expect("ATSP5\r", "?\r\r>");
    expect("ATSP0\r", "OK\r\r>");
    // UART baud commands
    expect("ATBRT10\r", "OK\r\r>");
    expect("ATBRD23\r", "OK\rELM327 v1.5\r");
    expect("\r", "OK\r\r>");
    // ISO-only settings accepted
    expect("ATKW0\r", "OK\r\r>");
    expect("ATSW00\r", "OK\r\r>");
    // Auto search, CAN preferred
    expect("0100\r", "SEARCHING...\r41 00 BE 3E B8 11\r\r>");
    expect("ATDP\r", "AUTO, ISO 15765-4 (CAN 11/500)\r\r>");
    expect("ATDPN\r", "A6\r\r>");
    expect("010C1\r", "41 0C 0F A0\r\r>");       // trailing response-count digit
    expect("\r", "41 0C 0F A0\r\r>");            // repeat
    expect("0902\r", "014\r0: 49 02 01 31 48 44\r1: 31 4B 48 4D 31 30 47\r2: 42 31 32 33 34 35 36\r\r>");
    expect("ATH1\r", "OK\r\r>");
    expect("0100\r", "7E8 06 41 00 BE 3E B8 11\r\r>");
    expect("0902\r", "7E8 10 14 49 02 01 31 48 44\r7E8 21 31 4B 48 4D 31 30 47\r7E8 22 42 31 32 33 34 35 36\r\r>");
    expect("ATS0\r", "OK\r\r>");
    expect("0100\r", "7E8064100BE3EB811\r\r>" );
    expect("ATS1\r", "OK\r\r>");
    expect("ATH0\r", "OK\r\r>");
    expect("ATSH7E0\r", "OK\r\r>");
    expect("0100\r", "41 00 BE 3E B8 11\r\r>");
    if (g_lastCanTx != 0x7E0) { g_fail++; printf("FAIL ATSH7E0 -> tx id %03X\n", g_lastCanTx); } else g_pass++;
    expect("2101\r", "7F 21 11\r\r>");
    expect("ATCRA7E8\r", "OK\r\r>");
    expect("ATCRA\r", "OK\r\r>");
    expect("01020304050607080\r", "?\r\r>");      // > 7 bytes
    expect("01G0\r", "?\r\r>");
    g_canBusy = 1;
    expect("0100\r", "BUS BUSY\r\r>");
    g_canBusy = 0;
    g_canPresent = false;
    expect("0100\r", "NO DATA\r\r>");

    // VPW
    expect("ATZ\r", "\rELM327 v1.5\r\r>");     // echo was off
    expect("ATE0\r", "ATE0\rOK\r\r>");
    expect("ATSP2\r", "OK\r\r>");
    expect("ATDP\r", "SAE J1850 VPW\r\r>");
    expect("ATDPN\r", "2\r\r>");
    g_vpwTx.clear();
    expect("0100\r", "41 00 BE 3E B8 11\r\r>");
    if (g_vpwTx.size() != 1 || g_vpwTx[0] != "686AF10100") { g_fail++; printf("FAIL vpw tx %s\n", g_vpwTx.empty() ? "-" : g_vpwTx[0].c_str()); } else g_pass++;
    expect("ATH1\r", "OK\r\r>");
    expect("0100\r", "48 6B 10 41 00 BE 3E B8 11 FA\r\r>");
    expect("ATH0\r", "OK\r\r>");
    expect("ATSH6C10F1\r", "OK\r\r>");
    g_vpwTx.clear();
    expect("3C01\r", "7C 01\r\r>");
    if (g_vpwTx.size() != 1 || g_vpwTx[0] != "6C10F13C01") { g_fail++; printf("FAIL vpw phys tx\n"); } else g_pass++;
    g_vpwPresent = false;
    expect("3C01\r", "NO DATA\r\r>");

    // Auto search falls through to VPW when CAN is silent; VPW preferred
    expect("ATZ\r", "\rELM327 v1.5\r\r>");
    expect("ATE0\r", "ATE0\rOK\r\r>");
    g_vpwPresent = true; g_canPresent = false;
    expect("0100\r", "SEARCHING...\r41 00 BE 3E B8 11\r\r>");
    expect("ATDPN\r", "A2\r\r>");
    expect("ATSP0\r", "OK\r\r>");
    g_vpwPresent = false;
    expect("0100\r", "SEARCHING...\rUNABLE TO CONNECT\r\r>");
    g_pref = 2; g_vpwPresent = true;
    g_vpwTx.clear();
    expect("0100\r", "SEARCHING...\r41 00 BE 3E B8 11\r\r>");
    expect("ATL1\r", "OK\r\n\r\n>");
    expect("ATDP\r", "AUTO, SAE J1850 VPW\r\n\r\n>");

    // Overflow
    std::string longc(90, '0'); longc += "\r";
    expect(longc.c_str(), "?\r\n\r\n>");

    // known J1850 CRC check vector: 68 6A F1 01 00 -> 17 (shown with ATH1 on a VPW reply above as FA)
    // Raw CAN mode (ATCAF0): what HD Maps Editor needs for the ECM flash program
    {
        auto lastTx = [](const char *want) {
            if (!g_rawTx.empty() && g_rawTx.back() == want) { g_pass++; return; }
            g_fail++; printf("FAIL raw tx\n  want: %s\n  got : %s\n", want, g_rawTx.empty() ? "-" : g_rawTx.back().c_str());
        };
        E.reset(); g_canPresent = true; g_canBusy = 0; g_rawTx.clear(); g_rawRx.clear();
        send("ATE0\r");
        expect("ATSP6\r", "OK\r\r>");
        expect("ATSH7E0\r", "OK\r\r>");
        expect("ATCAF0\r", "OK\r\r>");
        if (g_rawOn) g_pass++; else { g_fail++; printf("FAIL raw mode not entered\n"); }
        expect("ATCFC0\r", "OK\r\r>");
        expect("ATST08\r", "OK\r\r>");
        // single frame, 8 raw bytes, reply printed raw (PCI included)
        g_rawRx = {{0x7E8, {0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4, 0x00}}, {0x7E9, {0x01, 0x02}}};
        expect("0210030000000000\r", "06 50 03 00 32 01 F4 00\r\r>");
        lastTx("7E0:0210030000000000 wait=1 max=0 tmo=32 filt=7E8/7FF fc=0 fcid=000 fcdata=3000000000000000");
        expect("ATH1\r", "OK\r\r>");
        // multi-frame reply: First Frame + Consecutive Frames, one line each
        g_rawRx = {{0x7E8, {0x10, 0x0A, 0x62, 0xF1, 0xF5, 0x01, 0x02, 0x03}}, {0x7E8, {0x21, 0x04, 0x05, 0x06, 0x07, 0x00, 0x00, 0x00}}};
        // CFC0 + adaptive timing: stop right after the First Frame (the client must send FC first)
        expect("0322F1F500000000\r", "7E8 10 0A 62 F1 F5 01 02 03\r\r>");
        expect("ATAT0\r", "OK\r\r>");                 // plain ATST windows: everything within the timeout is shown
        expect("0322F1F500000000\r", "7E8 10 0A 62 F1 F5 01 02 03\r7E8 21 04 05 06 07 00 00 00\r\r>");
        expect("0322F1F5000000001\r", "7E8 10 0A 62 F1 F5 01 02 03\r\r>");          // response count 1
        lastTx("7E0:0322F1F500000000 wait=1 max=1 tmo=32 filt=7E8/7FF fc=0 fcid=000 fcdata=3000000000000000");
        expect("ATD1\r", "OK\r\r>");
        expect("3000000000000000\r", "7E8 8 10 0A 62 F1 F5 01 02 03\r7E8 8 21 04 05 06 07 00 00 00\r\r>");
        expect("ATD0\r", "OK\r\r>");
        expect("ATAT1\r", "OK\r\r>");
        // automatic flow control + custom FC + filter
        expect("ATCFC1\r", "OK\r\r>");
        expect("ATFCSM1\r", "?\r\r>");                 // needs FCSH + FCSD first
        expect("ATFCSH7E0\r", "OK\r\r>");
        expect("ATFCSD300005\r", "OK\r\r>");
        expect("ATFCSM1\r", "OK\r\r>");
        expect("ATCRA7E8\r", "OK\r\r>");
        send("0322F1F500000000\r");
        lastTx("7E0:0322F1F500000000 wait=1 max=0 tmo=32 filt=7E8/7FF fc=1 fcid=7E0 fcdata=3000050000000000");
        expect("ATFCSM0\r", "OK\r\r>");
        expect("ATCRA\r", "OK\r\r>");
        // ATR0: send only (e.g. consecutive frames of a download), nothing printed
        expect("ATR0\r", "OK\r\r>");
        expect("2101020304050607\r", "\r>");
        lastTx("7E0:2101020304050607 wait=0 max=0 tmo=32 filt=7E8/7FF fc=1 fcid=000 fcdata=3000000000000000");
        expect("ATR1\r", "OK\r\r>");
        g_rawRx.clear();
        expect("2101020304050607\r", "NO DATA\r\r>");
        expect("010203040506070809\r", "?\r\r>");     // 9 bytes
        g_canBusy = 1;
        expect("0210030000000000\r", "BUS BUSY\r\r>");
        g_canBusy = 0;
        // functional request: replies from any 7E8..7EF
        expect("ATD\r", "OK\r\r>");                    // defaults: formatted again, raw mode left
        if (!g_rawOn) g_pass++; else { g_fail++; printf("FAIL raw mode not left by ATD\n"); }
        expect("ATSP6\r", "OK\r\r>");
        expect("ATCAF0\r", "OK\r\r>");
        g_rawRx = {{0x7E8, {0x06, 0x41, 0x00, 0xBE, 0x3E, 0xB8, 0x11, 0x00}}, {0x7E9, {0x06, 0x41, 0x00, 0x80, 0x00, 0x00, 0x00, 0x00}}};
        expect("0201000000000000\r", "06 41 00 BE 3E B8 11 00\r06 41 00 80 00 00 00 00\r\r>");
        lastTx("7DF:0201000000000000 wait=1 max=0 tmo=200 filt=7E8/7F8 fc=1 fcid=000 fcdata=3000000000000000");
        expect("ATCAF1\r", "OK\r\r>");
        expect("0100\r", "41 00 BE 3E B8 11\r\r>");    // formatted path works again
        g_rawRx.clear();
    }

    // Adaptive timing in raw mode (ATAT1, default): ISO-TP aware listen windows
    {
        auto lastTxHas = [](const char *want) {
            if (!g_rawTx.empty() && g_rawTx.back().find(want) != std::string::npos) { g_pass++; return; }
            g_fail++; printf("FAIL raw tx lacks '%s': %s\n", want, g_rawTx.empty() ? "-" : g_rawTx.back().c_str());
        };
        auto winIs = [](std::vector<uint32_t> want) {
            if (g_rawWin == want) { g_pass++; return; }
            g_fail++; printf("FAIL windows:"); for (auto w : g_rawWin) printf(" %u", (unsigned)w); printf("\n");
        };
        E.reset(); g_rawTx.clear(); g_canBusy = 0;
        send("ATE0\r"); send("ATSP6\r"); send("ATSH7E0\r"); send("ATCAF0\r"); send("ATH1\r");
        // single-frame reply to a physical request: prompt at once, no tail
        g_rawRx = {{0x7E8, {0x06, 0x50, 0x03, 0x00, 0x32, 0x01, 0xF4, 0x00}}}; g_rawWin.clear();
        expect("0210030000000000\r", "7E8 06 50 03 00 32 01 F4 00\r\r>");
        winIs({0});
        // response pending (7F xx 78) keeps listening for the real answer
        g_rawRx = {{0x7E8, {0x03, 0x7F, 0x31, 0x78, 0, 0, 0, 0}}, {0x7E8, {0x04, 0x71, 0x01, 0xFF, 0x00, 0, 0, 0}}}; g_rawWin.clear();
        expect("0431010000000000\r", "7E8 03 7F 31 78 00 00 00 00\r7E8 04 71 01 FF 00 00 00 00\r\r>");
        winIs({5000, 0});
        // multi-frame reply with automatic FC: listen until the announced length is complete
        g_rawRx = {{0x7E8, {0x10, 0x0F, 0x62, 0xF1, 0xF5, 1, 2, 3}}, {0x7E8, {0x21, 4, 5, 6, 7, 8, 9, 10}}, {0x7E8, {0x22, 11, 12, 0, 0, 0, 0, 0}}}; g_rawWin.clear();
        expect("0322F1F500000000\r", "7E8 10 0F 62 F1 F5 01 02 03\r7E8 21 04 05 06 07 08 09 0A\r7E8 22 0B 0C 00 00 00 00 00\r\r>");
        winIs({200, 200, 0});
        // client-driven FC (ATCFC0) with block size 1: stop after FF, then after each block
        send("ATCFC0\r"); g_rawWin.clear();
        expect("0322F1F500000000\r", "7E8 10 0F 62 F1 F5 01 02 03\r\r>");
        g_rawRx = {{0x7E8, {0x21, 4, 5, 6, 7, 8, 9, 10}}, {0x7E8, {0x22, 11, 12, 0, 0, 0, 0, 0}}};
        expect("3001000000000000\r", "7E8 21 04 05 06 07 08 09 0A\r\r>");
        g_rawRx = {{0x7E8, {0x22, 11, 12, 0, 0, 0, 0, 0}}};
        expect("3001000000000000\r", "7E8 22 0B 0C 00 00 00 00 00\r\r>");
        winIs({0, 0, 0});
        // multi-frame REQUEST from the client (20 bytes: FF + 2 CFs): FC from the ECU ends the listen at
        // once, the middle CF does not wait at all (and honours STmin = 5 ms), the last CF waits for the reply
        g_rawRx = {{0x7E8, {0x30, 0x00, 0x05, 0, 0, 0, 0, 0}}}; g_rawWin.clear();
        expect("1014360101020304\r", "7E8 30 00 05 00 00 00 00 00\r\r>");
        winIs({0});
        ElmEngine::Info ib; E.info(ib); const uint32_t ndBefore = ib.noData;
        g_rawRx = {{0x7E8, {0x02, 0x76, 0x01, 0, 0, 0, 0, 0}}};
        expect("2105060708090A0B\r", "NO DATA\r\r>");
        lastTxHas("wait=0");
        expect("220C0D0E0F101112\r", "7E8 02 76 01 00 00 00 00 00\r\r>");
        lastTxHas("wait=1");
        {   ElmEngine::Info i; E.info(i);
            if (i.noData == ndBefore) g_pass++; else { g_fail++; printf("FAIL mid-message CF counted as NO DATA\n"); } }
        // ECU block size 1: an FC is expected after every CF, so every CF listens
        g_rawRx = {{0x7E8, {0x30, 0x01, 0x00, 0, 0, 0, 0, 0}}};
        expect("101B360101020304\r", "7E8 30 01 00 00 00 00 00 00\r\r>");
        expect("2105060708090A0B\r", "7E8 30 01 00 00 00 00 00 00\r\r>");
        lastTxHas("wait=1");
        g_rawRx.clear();
        // ATRV in raw mode must not use the bus
        expect("ATRV\r", "12.4V\r\r>");
        if (g_voltBus == 0) g_pass++; else { g_fail++; printf("FAIL ATRV used the bus in raw mode\n"); }
        send("ATCAF1\r"); send("ATRV\r");
        if (g_voltBus == 1) g_pass++; else { g_fail++; printf("FAIL ATRV did not read in formatted mode\n"); }
    }

    // HD Maps Editor: exact start-up sequence, ATAT0 windows, interrupt by character, ATMA
    {
        E.reset();
        g_canPresent = true; g_pref = 6; g_canBusy = 0; g_rawRx.clear(); g_rawIntAfter = -1;
        expect("ATZ\r", "ATZ\r\rELM327 v1.5\r\r>");
        expect("ATE0\r", "ATE0\rOK\r\r>");
        const char *okCmds[] = {"ATE0\r", "ATL0\r", "ATS0\r", "ATH1\r", "ATD0\r", "ATSP6\r", "ATCAF0\r", "ATCFC1\r",
                                "ATFCSH7E0\r", "ATFCSD300000\r", "ATFCSM1\r", "ATSH7E0\r", "ATCRA7E8\r", "ATH0\r",
                                "ATAT0\r", "ATSTFF\r", "ATR1\r"};
        for (const char *c : okCmds) expect(c, "OK\r\r>");
        expect("STI\r", "?\r\r>");
        // a space at the prompt is ignored: nothing comes back
        expect(" ", "");
        // ATAT0: every frame restarts the full ATST window (0xFF * 4 = 1020 ms), no early prompt even after
        // a complete Single Frame, so the extra frames of the original tool (7F 00 00, 06 23 ...) are not lost
        g_rawRx = {{0x7E8, {0x03, 0x62, 0xF1, 0x90, 0, 0, 0, 0}}, {0x7E8, {0x03, 0x7F, 0x00, 0x00, 0, 0, 0, 0}}};
        g_rawWin.clear();
        expect("0322F19000000000\r", "0362F19000000000\r037F000000000000\r\r>");
        if (g_rawWin == std::vector<uint32_t>({1020, 1020})) g_pass++; else { g_fail++; printf("FAIL ATAT0 windows\n"); }
        if (g_rawTx.back().find("tmo=1020") != std::string::npos && g_rawTx.back().find("fc=1 fcid=7E0 fcdata=3000000000000000") != std::string::npos) g_pass++;
        else { g_fail++; printf("FAIL ATAT0 request: %s\n", g_rawTx.back().c_str()); }
        // a character typed while listening: the frames so far, then just the prompt
        g_rawIntAfter = 1;
        expect("0322F19000000000\r", "0362F19000000000\r\r>");
        // ... and with nothing received yet: STOPPED (never NO DATA)
        g_rawIntAfter = 0;
        expect("0322F19000000000\r", "STOPPED\r\r>");
        g_rawIntAfter = -1;
        // ATR0: the frame leaves, nothing is listened for, only the prompt comes back
        expect("ATR0\r", "OK\r\r>");
        expect("2101020304050607\r", "\r>");
        if (g_rawTx.back().find("wait=0") != std::string::npos) g_pass++; else { g_fail++; printf("FAIL ATR0 listened\n"); }
        expect("ATR1\r", "OK\r\r>");
        // ATMA: frames that pass the filter, then STOPPED when the client types
        g_rawRx = {{0x7E8, {0x03, 0x7F, 0x31, 0x78, 0, 0, 0, 0}}, {0x7DF, {0x02, 0x3E, 0x80, 0, 0, 0, 0, 0}},
                   {0x7E8, {0x02, 0x71, 0x01, 0, 0, 0, 0, 0}}};
        expect("ATMA\r", "037F317800000000\r0271010000000000\rSTOPPED\r\r>");
        if (g_monFilt == "7E8/7FF") g_pass++; else { g_fail++; printf("FAIL ATMA filter %s\n", g_monFilt.c_str()); }
        g_rawRx.clear();
        expect("ATMA\r", "STOPPED\r\r>");
        expect("ATCRA\r", "OK\r\r>");
        send("ATMA\r");
        if (g_monFilt == "000/000") g_pass++; else { g_fail++; printf("FAIL ATMA without filter %s\n", g_monFilt.c_str()); }
        g_canBusy = 1; expect("ATMA\r", "BUS BUSY\r\r>"); g_canBusy = 0;
        send("ATSP2\r"); expect("ATMA\r", "?\r\r>");
        send("ATCAF1\r");
    }

    // Status-page info: counters, last command / answer, session settings
    {
        E.reset();
        g_canPresent = true; g_vpwPresent = true; g_pref = 6; g_canBusy = 0;
        send("ATE0\r"); send("ATSP6\r"); send("ATSH7E0\r"); send("ATST19\r"); send("ATH1\r");
        ElmEngine::Info i0; E.info(i0);
        const uint32_t nd0 = i0.noData, bb0 = i0.busBusy, er0 = i0.errors;
        send("0100\r");
        ElmEngine::Info i; E.info(i);
        bool ok = strcmp(i.lastCmd, "0100") == 0 && strcmp(i.lastResp, "7E8 06 41 00 BE 3E B8 11") == 0 &&
                  i.timeoutMs == 100 && i.headers && !i.echo && i.headerSet && i.header[1] == 0x07 && i.header[2] == 0xE0;
        g_canPresent = false; send("010C\r"); E.info(i);
        ok = ok && i.noData == nd0 + 1 && strcmp(i.lastResp, "NO DATA") == 0;
        g_canBusy = 1; send("010C\r"); E.info(i);
        ok = ok && i.busBusy == bb0 + 1 && strcmp(i.lastResp, "BUS BUSY") == 0;
        g_canBusy = 0; g_vpwPresent = false; send("ATSP0\r"); send("0100\r"); E.info(i);
        ok = ok && i.errors == er0 + 1 && strcmp(i.lastResp, "UNABLE TO CONNECT") == 0;
        if (ok) g_pass++; else { g_fail++; printf("FAIL info(): cmd=%s resp=%s nd=%u bb=%u er=%u\n", i.lastCmd, i.lastResp, (unsigned)i.noData, (unsigned)i.busBusy, (unsigned)i.errors); }
    }

    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
