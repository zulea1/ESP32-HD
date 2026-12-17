// PC test for the GVRET and SLCAN engines (src/common/can_adapters.*).
// Build: g++ -std=c++17 -Wall -Wextra -I../../src/common test_adapters.cpp ../../src/common/can_adapters.cpp -o /tmp/test_adapters
#include "can_adapters.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

static std::string g_out;
static std::vector<std::string> g_tx;
static bool g_txOk = true;
static uint32_t g_us = 0x11223344, g_br = 500000;
static int g_pass = 0, g_fail = 0;

static void wr(const char *s, size_t n, void *) { g_out.append(s, n); }
static bool tx(void *, uint32_t id, bool ext, bool rtr, const uint8_t *d, uint8_t len) {
    char h[64]; int k = sprintf(h, "%X%s%s:", (unsigned)id, ext ? "x" : "", rtr ? "r" : "");
    for (uint8_t i = 0; i < len; i++) k += sprintf(h + k, "%02X", d[i]);
    g_tx.push_back(h);
    return g_txOk;
}
static uint32_t us(void *) { return g_us; }
static uint32_t br(void *) { return g_br; }

static std::string hex(const std::string &s) {
    std::string o; char b[4];
    for (unsigned char c : s) { sprintf(b, "%02X", c); o += b; }
    return o;
}
static std::string esc(const std::string &s) {
    std::string o;
    for (char c : s) { if (c == '\r') o += "\\r"; else if (c == '\a') o += "\\a"; else o += c; }
    return o;
}
static void check(const char *what, const std::string &got, const std::string &want) {
    if (got == want) { g_pass++; return; }
    g_fail++; printf("FAIL %s\n  want: %s\n  got : %s\n", what, want.c_str(), got.c_str());
}

static GvretEngine G;
static std::string gv(std::initializer_list<int> bytes) {
    std::vector<uint8_t> v; for (int b : bytes) v.push_back((uint8_t)b);
    g_out.clear(); G.feed(v.data(), v.size()); return hex(g_out);
}
static SlcanEngine S;
static std::string sl(const char *cmd) { g_out.clear(); S.feed((const uint8_t *)cmd, strlen(cmd)); return esc(g_out); }

int main() {
    const CanAdapterBus bus = { wr, tx, us, br, nullptr };

    // ---------------- GVRET ----------------
    G.begin(bus);
    check("gvret binary on", gv({0xE7, 0xE7}), "");
    check("gvret numbuses", gv({0xF1, 0x0C}), "F10C01");
    check("gvret params", gv({0xF1, 0x06}), "F1060120A10700" "0000000000");
    check("gvret devinfo", gv({0xF1, 0x07}), "F1076A0220000000");
    // SavvyCAN sends time sync immediately followed by the validation command: both must answer
    check("gvret timesync+keepalive", gv({0xF1, 0x01, 0xF1, 0x09}), "F10144332211" "F109DEAD");
    check("gvret ext buses", gv({0xF1, 0x0D}), "F10D" + std::string(30, '0'));
    check("gvret dig", gv({0xF1, 0x02}), "F1020000");
    // client -> bus: F1 00 id(4, LSB first) bus len data checksum
    g_tx.clear();
    check("gvret tx", gv({0xF1, 0x00, 0xE0, 0x07, 0x00, 0x00, 0x00, 0x03, 0x02, 0x10, 0x03, 0x00}), "");
    check("gvret tx frame", g_tx.size() == 1 ? g_tx[0] : "none", "7E0:021003");
    // two frames back to back, the second extended and split over two feeds
    g_tx.clear();
    gv({0xF1, 0x00, 0xDF, 0x07, 0x00, 0x00, 0x00, 0x08, 1, 2, 3, 4, 5, 6, 7, 8, 0x00, 0xF1, 0x00, 0x56, 0x34});
    gv({0x12, 0x80, 0x00, 0x00, 0x00});
    check("gvret tx 2", g_tx.size() == 2 ? g_tx[0] + " " + g_tx[1] : "wrong count", "7DF:0102030405060708 123456x:");
    // bus 1 does not exist; refused frames are counted
    g_tx.clear();
    gv({0xF1, 0x00, 0xE0, 0x07, 0x00, 0x00, 0x01, 0x01, 0xAA, 0x00});
    check("gvret bus 1", g_tx.empty() && G.txRefused() == 1 && G.txFrames() == 3 ? "ok" : "bad", "ok");
    // bus -> client: F1 00 micros(4) id(4) len data 00
    g_out.clear(); { const uint8_t d[3] = {0x02, 0x50, 0x03}; G.onFrame(0x7E8, false, false, d, 3); }
    check("gvret rx", hex(g_out), "F100" "44332211" "E8070000" "03" "025003" "00");
    g_out.clear(); { const uint8_t d[1] = {0x55}; G.onFrame(0x18DAF110, true, false, d, 1); }
    check("gvret rx ext", hex(g_out), "F100" "44332211" "10F1DA98" "01" "55" "00");
    g_out.clear();
    check("gvret rx rtr", G.onFrame(0x7E8, false, true, nullptr, 0) ? "sent" : "skipped", "skipped");
    // echo command: the frame comes back, nothing is transmitted
    g_tx.clear();
    check("gvret echo", gv({0xF1, 0x0B, 0xE8, 0x07, 0x00, 0x00, 0x00, 0x01, 0x7F, 0x00}), "F100" "44332211" "E8070000" "01" "7F" "00");
    check("gvret echo no tx", g_tx.empty() ? "ok" : "sent", "ok");
    // bus setup with the listen-only flag: transmit is refused from then on, the bit rate does not change
    gv({0xF1, 0x05, 0x90, 0xD0, 0x03, 0xE0, 0, 0, 0, 0, 0x00});
    check("gvret listen only", gv({0xF1, 0x06}), "F1061120A10700" "0000000000");
    g_tx.clear();
    gv({0xF1, 0x00, 0xE0, 0x07, 0x00, 0x00, 0x00, 0x01, 0xAA, 0x00});
    check("gvret listen only tx", g_tx.empty() ? "refused" : "sent", "refused");
    gv({0xF1, 0x05, 0x20, 0xA1, 0x07, 0xC0, 0, 0, 0, 0, 0x00});
    gv({0xF1, 0x00, 0xE0, 0x07, 0x00, 0x00, 0x00, 0x01, 0xAA, 0x00});
    check("gvret normal again", g_tx.size() == 1 ? "sent" : "refused", "sent");
    // ignored commands with payload do not desynchronise the parser
    check("gvret skip", gv({0xF1, 0x08, 0x10, 0xF1, 0x04, 0xFF, 0xF1, 0x0A, 0x01, 0xF1, 0x0E, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 0xF1, 0x09}), "F109DEAD");
    G.reset();
    check("gvret reset", G.txFrames() == 0 && !G.listenOnly() ? "ok" : "bad", "ok");

    // ---------------- SLCAN ----------------
    S.begin(bus);
    check("slcan sync", sl("\r\r\r"), "\\r\\r\\r");
    check("slcan V", sl("V\r"), "V1013\\r");
    check("slcan N", sl("N\r"), "NHD21\\r");
    check("slcan S6", sl("S6\r"), "\\r");
    check("slcan S5", sl("S5\r"), "\\a");
    check("slcan s", sl("s031C\r"), "\\a");
    { const uint8_t d[2] = {1, 2}; g_out.clear(); check("slcan closed rx", S.onFrame(0x7E8, false, false, d, 2) || !g_out.empty() ? "sent" : "dropped", "dropped"); }
    check("slcan tx closed", sl("t7E0100\r"), "\\a");
    check("slcan O", sl("O\r"), "\\r");
    check("slcan S while open", sl("S6\r"), "\\a");
    g_tx.clear();
    check("slcan t", sl("t7E03021003\r"), "z\\r");
    check("slcan T", sl("T18DAF11020102\r"), "Z\\r");
    check("slcan r", sl("r7DF0\r"), "z\\r");
    check("slcan t lf", sl("t7df8AABBCCDDEEFF0011\r\n"), "z\\r");
    check("slcan tx frames", g_tx.size() == 4 ? g_tx[0] + " " + g_tx[1] + " " + g_tx[2] + " " + g_tx[3] : "wrong count",
          "7E0:021003 18DAF110x:0102 7DFr: 7DF:AABBCCDDEEFF0011");
    check("slcan bad len", sl("t7E0302100\r"), "\\a");
    check("slcan bad dlc", sl("t7E09\r"), "\\a");
    check("slcan bad hex", sl("t7G0100\r"), "\\a");
    check("slcan bad id", sl("T2000000010A\r"), "\\a");
    check("slcan long", sl("t7E0800112233445566778899AABBCCDDEEFF\r"), "\\a");
    g_txOk = false; check("slcan tx refused", sl("t7E0100\r"), "\\a"); g_txOk = true;
    check("slcan counters", S.txFrames() == 4 && S.txRefused() >= 2 ? "ok" : "bad", "ok");
    { const uint8_t d[3] = {0x02, 0x50, 0x03}; g_out.clear(); S.onFrame(0x7E8, false, false, d, 3); check("slcan rx", esc(g_out), "t7E83025003\\r"); }
    { const uint8_t d[1] = {0x55}; g_out.clear(); S.onFrame(0x18DAF110, true, false, d, 1); check("slcan rx ext", esc(g_out), "T18DAF110155\\r"); }
    { g_out.clear(); S.onFrame(0x7E8, false, true, nullptr, 2); check("slcan rx rtr", esc(g_out), "r7E82\\r"); }
    check("slcan Z1", sl("Z1\r"), "\\r");
    g_us = 61234000;   // 61234 ms -> 1234 = 0x04D2
    { const uint8_t d[1] = {0xAA}; g_out.clear(); S.onFrame(0x7E8, false, false, d, 1); check("slcan rx ts", esc(g_out), "t7E81AA04D2\\r"); }
    check("slcan Z0", sl("Z0\r"), "\\r");
    check("slcan F", sl("F\r"), "F00\\r");
    check("slcan M", sl("M00000000\r"), "\\r");
    check("slcan unknown", sl("Q1\r"), "\\a");
    check("slcan C", sl("C\r"), "\\r");
    check("slcan L", sl("L\r"), "\\r");
    check("slcan tx listen", sl("t7E0100\r"), "\\a");
    { const uint8_t d[1] = {0xAA}; g_out.clear(); S.onFrame(0x7E8, false, false, d, 1); check("slcan rx listen", esc(g_out), "t7E81AA\\r"); }
    g_br = 250000; sl("C\r");
    check("slcan S5 at 250k", sl("S5\r"), "\\r");

    printf("%d passed, %d failed\n", g_pass, g_fail);
    return g_fail ? 1 : 0;
}
