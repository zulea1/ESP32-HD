/**
 * ============================================================================
 * File      : src/common/elm_engine.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2)
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * Version   : see FIRMWARE_VERSION_STR / FIRMWARE_BUILD_NUM_STR in src/common/config.h
 * ============================================================================
 * ELM327 command interpreter (AT commands + OBD hex requests), transport-agnostic.
 *
 * This file has NO Arduino / FreeRTOS / socket dependency on purpose: it only parses the
 * characters it is fed and talks to the vehicle through the ElmBus callbacks. elm_server.cpp
 * binds those callbacks to the firmware's existing transport (UdsHandler::rawTransaction for
 * CAN/ISO-TP, VpwHandler::rawFramesVpw for J1850-VPW) and to the TCP socket; the PC test in
 * tools/host_test_elm/ binds them to a simulator.
 *
 * Supported protocols (ATSP / ATTP):
 *   0 / A6 / A2  automatic (tries the bus selected in the web UI first, then the other one)
 *   6            ISO 15765-4 CAN, 11-bit, 500 kbps
 *   2            SAE J1850 VPW, 10.4 kbps
 * Every other protocol number answers "?" (not supported by this hardware).
 * CAN can be used formatted (ATCAF1, default: ISO-TP done by the firmware) or raw (ATCAF0: the
 * client sends and receives whole CAN frames and does its own ISO-TP, e.g. to talk to an ECM
 * flash program). ATMA monitors CAN (all standard frames, or those passing ATCRA / ATCF+ATCM)
 * until the client sends any character.
 * ============================================================================
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

// One raw CAN exchange (ATCAF0).
struct ElmRawReq {
    uint16_t txId;
    const uint8_t *data;      // sent as-is, DLC = len (no ISO-TP PCI added)
    uint8_t  len;             // 1..8
    bool     wait;            // false (ATR0): send only, do not listen
    uint32_t timeoutMs;       // listen window, restarted after every received frame (ATST)
    uint8_t  maxFrames;       // stop after this many frames (0 = until the window expires)
    uint16_t filtId, filtMask;// receive filter: (id & filtMask) == (filtId & filtMask)
    bool     autoFc;          // ATCFC1: answer a First Frame with a Flow Control frame
    uint16_t fcId;            // Flow Control CAN id (0 = the request id, or reply id - 8 after a 7DF request)
    uint8_t  fcData[8];       // Flow Control frame (always sent with DLC 8)
    uint8_t  postDelayMs;     // wait == false: pause after the transmit (ISO-TP STmin of the receiver)
};

struct ElmBus {
    // CAN 11-bit ISO-TP request. Returns 1 = reply in resp (reassembled payload, SID first),
    // 0 = no reply, -1 = bus busy (lock held by another function), -2 = transmit error.
    int (*can)(void *ctx, uint16_t txId, const uint8_t *req, uint8_t reqLen, uint32_t timeoutMs,
               uint8_t *resp, uint16_t respMax, uint16_t *respLen, uint16_t *rxId);
    // J1850-VPW: send `frame` (3 header bytes + data, CRC added by the PHY) and hand every received
    // frame (header + data, CRC stripped) to sink() until `timeoutMs` passes with nothing accepted.
    // Returns the number of frames sink() accepted, -1 = bus busy, -2 = transmit error.
    int (*vpw)(void *ctx, const uint8_t *frame, uint8_t frameLen, uint32_t timeoutMs,
               bool (*sink)(const uint8_t *f, uint8_t n, void *sinkCtx), void *sinkCtx);
    // Raw CAN mode (ATCAF0): canRawMode(on) is called when the mode is entered/left; canRaw() sends
    // one CAN frame exactly as given and hands every received frame that passes the filter to sink().
    // The first frame is awaited for req.timeoutMs; sink() returns how long to wait for the NEXT frame
    // (0 = stop listening now). As on a real ELM327, any character received from the client while
    // listening ends the listening at once (*interrupted = true; that character is discarded).
    // Returns the number of frames given to sink(), -1 = bus busy, -2 = transmit error.
    void (*canRawMode)(void *ctx, bool on);
    int (*canRaw)(void *ctx, const ElmRawReq &req,
                  uint32_t (*sink)(uint16_t rxId, const uint8_t *data, uint8_t dlc, void *sinkCtx), void *sinkCtx,
                  bool *interrupted);
    // ATMA: hand every received standard frame with (id & filtMask) == (filtId & filtMask) to sink()
    // until the client sends any character (discarded) or disconnects. Nothing is transmitted.
    // Returns the number of frames, -1 = bus busy, -2 = not possible.
    int (*canMonitor)(void *ctx, uint16_t filtId, uint16_t filtMask,
                      uint32_t (*sink)(uint16_t rxId, const uint8_t *data, uint8_t dlc, void *sinkCtx), void *sinkCtx);
    // Battery voltage for ATRV. mayUseBus: the engine is in formatted CAN mode, so a fresh value may
    // be read from the ECM; otherwise only a cached value may be returned. false = unknown.
    bool (*voltage)(void *ctx, bool mayUseBus, float *volts);
    // Which bus to try first when the protocol is automatic: 6 (CAN) or 2 (VPW).
    uint8_t (*preferred)(void *ctx);
    void *ctx;
};

class ElmEngine {
public:
    typedef void (*WriteFn)(const char *s, size_t n, void *ctx);

    void begin(const ElmBus &bus, WriteFn write, void *writeCtx);
    void reset();                                   // ATZ / ATWS / new client: power-on defaults
    void feed(const uint8_t *data, size_t n);       // raw bytes from the client
    void protocolName(char *buf, size_t n) const;   // ATDP text
    uint32_t requests() const { return m_requests; }

    // Read-only session info for the status page (no bus access).
    struct Info {
        const char *lastCmd;      // last command line received (spaces stripped, upper case)
        const char *lastResp;     // first line of the answer to the last OBD request
        uint32_t noData, busBusy, errors;   // OBD requests that ended in NO DATA / BUS BUSY / bus error or UNABLE TO CONNECT
        uint32_t timeoutMs;       // ATST
        bool     echo, headers, spaces, linefeeds, headerSet, rawCan;
        uint8_t  header[3];       // ATSH (valid when headerSet; otherwise the protocol default is used)
    };
    void info(Info &i) const;

    static const char *const ID_STRING;             // "ELM327 v1.5"

private:
    void execLine();
    void execAt(const char *c);
    void execObd(const char *c);
    // 1 = reply printed, 0 = no reply, -1 = bus busy ("BUS BUSY" printed), -2 = bus/transmit error
    int  runCan(const uint8_t *d, uint8_t n, bool searching);
    int  runVpw(const uint8_t *d, uint8_t n, bool searching);
    void runCanRaw(const uint8_t *d, uint8_t n, uint8_t respCount);
    static uint32_t rawSink(uint16_t rxId, const uint8_t *data, uint8_t dlc, void *ctx);
    bool rawPlanTx(const uint8_t *d, uint8_t n, uint8_t &postDelayMs);   // false = no reply can follow this frame
    uint32_t rawNextWindow(const uint8_t *f, uint8_t dlc);
    void setCaf(bool formatted);
    static bool vpwSink(const uint8_t *f, uint8_t n, void *ctx);

    void out(const char *s);
    void eol();
    void line(const char *s) { out(s); eol(); }
    void hexBytes(const uint8_t *b, size_t n, bool leadingSep);
    void prompt();

    ElmBus   m_bus = {};
    WriteFn  m_write = nullptr;
    void    *m_wctx = nullptr;

    char     m_line[72];
    uint8_t  m_len = 0;
    bool     m_overflow = false;
    char     m_last[72];

    bool     m_echo, m_lf, m_spaces, m_headers, m_dlc;
    bool     m_awaitBrd;          // ATBRD answered, waiting for the client's confirming CR
    bool     m_caf;               // ATCAF: true = formatted (ISO-TP by the firmware), false = raw CAN frames
    bool     m_cfc;               // ATCFC: automatic Flow Control in raw mode
    bool     m_resp;              // ATR: wait for responses (raw mode)
    bool     m_filtSet;           // ATCRA / ATCF / ATCM given
    uint16_t m_filtId, m_filtMask;
    uint8_t  m_fcMode;            // ATFCSM 0 = automatic, 1 = user header + data, 2 = user data
    uint16_t m_fcHdr;             // ATFCSH
    uint8_t  m_fcData[5];         // ATFCSD
    uint8_t  m_fcLen;
    // Adaptive timing for raw mode (ATAT1/ATAT2, default on; ATAT0 = plain ATST windows). The engine
    // follows the ISO-TP framing of what the client sends and what the ECU answers, so it can stop
    // listening as soon as a reply is complete instead of always waiting the full ATST time.
    bool     m_adaptive;
    bool     m_functional;        // last raw request went to 7DF (several ECUs may answer)
    uint16_t m_rxRemain;          // bytes of a multi-frame reply still to come
    uint8_t  m_rxBs, m_rxBsCount; // block size from the client's own Flow Control frame
    uint16_t m_txRemain;          // bytes of the client's multi-frame request still to be sent
    uint8_t  m_txBs, m_txBsCount, m_txSt;   // from the ECU's Flow Control frame
    uint8_t  m_proto;             // 0 = auto, 2 = VPW, 6 = CAN
    bool     m_auto;              // protocol chosen by search (ATSP0 / ATSP Ax)
    uint8_t  m_active;            // protocol in use once known (0 while an auto search has not succeeded)
    bool     m_hdrSet;
    uint8_t  m_hdr[3];
    uint8_t  m_vpwRx;             // ATSR / ATRA receive address (0 = tester address from the header)
    uint8_t  m_st;                // ATST value (x 4 ms)
    uint32_t m_requests = 0;
    uint32_t m_noData = 0, m_busBusy = 0, m_errors = 0;
    char     m_lastResp[40];      // first line of the last OBD answer (status page)
    uint8_t  m_respLen = 0;
    bool     m_capture = false;   // out() is copying into m_lastResp
    uint8_t  m_vpwHdrSrc = 0xF1;  // source byte of the last VPW request (own-frame filter)
    uint16_t m_vpwFrames = 0;
};
