/**
 * ============================================================================
 * File      : src/common/can_adapters.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2)
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * Version   : see FIRMWARE_VERSION_STR / FIRMWARE_BUILD_NUM_STR in src/common/config.h
 * ============================================================================
 * Two more "adapter" protocols for the TCP adapter server (src/common/elm_server.*), next to
 * ELM327. Both are plain CAN bridges (no J1850 VPW) and, unlike ELM327, stream every received
 * frame to the client:
 *
 *   GvretEngine - GVRET binary protocol (SavvyCAN "network connection (GVRET)", TCP port 23),
 *                 as implemented by ESP32RET / A0RET. One CAN bus (bus 0), classic CAN only.
 *   SlcanEngine - LAWICEL / SLCAN ASCII protocol (CAN232 / CANUSB command set: S O L C t T r R
 *                 F V N Z ...), e.g. python-can "slcan" over socket://.
 *
 * The engines have no Arduino / FreeRTOS dependency (PC test: tools/host_test_elm). The server
 * gives them a byte sink, a transmit function and a clock; the CAN ID filter and the bus lock
 * live in the server.
 * ============================================================================
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

struct CanAdapterBus {
    void     (*write)(const char *data, size_t n, void *ctx);                     // bytes to the client
    // Put one frame on the bus. false = refused (filter, bus busy, driver error).
    bool     (*tx)(void *ctx, uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t len);
    uint32_t (*micros)(void *ctx);
    uint32_t (*bitrate)(void *ctx);                                               // the bus bit rate (fixed by the firmware settings)
    void *ctx;
};

class GvretEngine {
public:
    void begin(const CanAdapterBus &bus) { m_bus = bus; reset(); }
    void reset();                                           // new client
    void feed(const uint8_t *data, size_t n);               // bytes from the client
    // One received frame -> client. false = not forwarded (GVRET has no remote frames).
    bool onFrame(uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t dlc);
    uint32_t txFrames() const { return m_txFrames; }        // frames the client put on the bus
    uint32_t txRefused() const { return m_txRefused; }
    bool listenOnly() const { return m_listenOnly; }

private:
    enum State : uint8_t { IDLE, COMMAND, FRAME, ECHO, SETUP, SKIP };
    void put(const uint8_t *b, size_t n) { m_bus.write((const char *)b, n, m_bus.ctx); }
    void command(uint8_t c);
    CanAdapterBus m_bus = {};
    State    m_state = IDLE;
    uint8_t  m_step = 0, m_skip = 0;
    uint32_t m_word = 0;                                    // id / bus setup word being assembled
    uint8_t  m_frameBus = 0, m_frameLen = 0, m_data[8] = {};
    bool     m_listenOnly = false;
    uint32_t m_txFrames = 0, m_txRefused = 0;
};

class SlcanEngine {
public:
    void begin(const CanAdapterBus &bus) { m_bus = bus; reset(); }
    void reset();
    void feed(const uint8_t *data, size_t n);
    bool onFrame(uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t dlc);   // false = channel closed
    uint32_t txFrames() const { return m_txFrames; }
    uint32_t txRefused() const { return m_txRefused; }
    bool isOpen() const { return m_open; }
    bool listenOnly() const { return m_listenOnly; }

private:
    void exec();
    void out(const char *s, size_t n) { m_bus.write(s, n, m_bus.ctx); }
    void ok()  { out("\r", 1); }
    void err() { out("\a", 1); }
    CanAdapterBus m_bus = {};
    char     m_line[32] = {};
    uint8_t  m_len = 0;
    bool     m_overflow = false, m_open = false, m_listenOnly = false, m_timestamp = false;
    uint32_t m_txFrames = 0, m_txRefused = 0;
};
