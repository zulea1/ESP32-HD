/**
 * ============================================================================
 * File      : src/vpw/handler/vpw_hwtest.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2) + J1850-VPW
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * ============================================================================
 * VpwHwTest is bare-metal bench tooling for the J1850-VPW PHY (src/vpw/driver/vpw_phy.*) -
 * NOT part of the UdsHandler-mirrored diagnostic operation surface (that's VpwHandler, see
 * vpw_handler.h). It exists purely to validate a VPW transceiver/wiring build-up on the bench,
 * with a scope or a second tester, before any ECU module is ever involved:
 *
 *   - Hardware VPW test: transmit a fixed, user-supplied frame on a loop (continuous stream or a
 *     periodic gap) so the TX path can be probed on a scope or sniffed by another tool. Runs in a
 *     background FreeRTOS task so Start/Stop are instant HTTP calls that don't block the web server.
 *
 *   - Loopback self-test: J1850-VPW is a single bidirectional wire, so a correctly wired
 *     transceiver loops every frame it drives back onto its own RX pin in the same bit time. This
 *     arms the receiver, transmits, and captures+verifies the echo (CRC checked by VpwPhy::recv())
 *     byte-for-byte against what was sent, N times, and reports a pass/fail tally - the fastest way
 *     to confirm a bench build-up (transceiver, pins, pull-ups) is electrically sound without a
 *     real ECU on the bus at all.
 *
 * Independent of VpwHandler/UdsHandler and of the module catalog - uses VpwPhy directly.
 * ============================================================================
 */
#pragma once
#include <Arduino.h>

struct VpwLoopbackResult {
    uint16_t sent;
    uint16_t ok;
    uint16_t failed;
    uint16_t timeouts;
    uint16_t crc_errors;
    uint16_t mismatches;
};

class VpwHwTest {
public:
    // Raw TX loop (bench test - no module expected to respond, nothing is parsed). `frame` must NOT
    // include the CRC byte (VpwPhy::send() appends it, exactly like every other VPW transmit in this
    // project). periodMs: 0 = back-to-back continuous stream, else a gap between sends (the caller/
    // web layer caps this at 5000 ms). Runs in a background task; returns immediately.
    static bool     startTxLoop(const uint8_t* frame, uint8_t len, uint32_t periodMs);
    static void     stopTxLoop();
    static bool     isTxLoopRunning();
    static uint32_t txLoopCount();   // frames sent since the loop was started

    // Loopback self-test: sends `frames` copies of `frame` (max 1000), with the receiver armed
    // immediately before each transmit (so it's listening during the transmit, not just after), and
    // compares each echoed frame byte-for-byte against what was sent. Synchronous - bounded by
    // `frames`, yields periodically so it never trips the watchdog. Refuses (returns sent=0) while a
    // TX loop above is running, since both would contend for the TX channel.
    static VpwLoopbackResult runLoopback(const uint8_t* frame, uint8_t len, uint16_t frames);
};
