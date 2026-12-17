/**
 * ============================================================================
 * File      : src/vpw/driver/vpw_phy.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2) + J1850-VPW
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * ============================================================================
 * Software J1850-VPW (SAE J1850 Variable Pulse Width, 10.4 kbps) physical layer
 * built on the ESP32 RMT peripheral. RMT generates/measures the pulse widths in
 * hardware (1 us tick), which is exactly what VPW's variable-pulse-width coding
 * needs; the surrounding software does framing and the J1850 CRC-8. Ported from
 * the ESP32-HD-EMU bike simulator's VPW responder PHY, which is itself generic
 * (TX a frame / RX a frame) - the tester just uses it in the opposite direction
 * (TX requests, RX responses) instead of (RX requests, TX responses).
 *
 * HARDWARE: VPW is a single-wire bus that swings ~0..8 V, so the ESP32 cannot
 * drive it directly. A J1850 VPW transceiver (e.g. ON Semi NCV7356) sits between
 * these two logic-level GPIOs and the bus. TX GPIO -> transceiver TXD (logic
 * high = bus active), RX GPIO <- transceiver RXD (logic high = bus active).
 * These pins are configurable (Settings) and are entirely separate from the
 * CAN TJA1043 pins/driver (src/can/driver/can_driver.*) - this PHY is never
 * used by, and never calls into, the CAN side of this project.
 *
 * SYMBOL TIMING (us): SOF active 200 | short 64 | long 128 | EOF passive >=280.
 *   Pulses alternate active/passive starting active (SOF). After SOF the first
 *   data bit is a PASSIVE pulse, then ACTIVE, and so on.
 *   active  pulse: short(64)="1", long(128)="0"
 *   passive pulse: short(64)="0", long(128)="1"
 *   Total data bits are always a multiple of 8 (even), so the last data pulse is
 *   active and the trailing idle-low naturally forms the EOF.
 * ============================================================================
 */
#pragma once
#include <Arduino.h>

class VpwPhy {
public:
    // Create the RMT TX/RX channels on the given GPIOs (1 us resolution).
    // Returns false if the RMT channels could not be allocated.
    static bool begin(uint8_t txPin, uint8_t rxPin);
    static void end();
    static bool isReady();

    // SAE J1850 CRC-8 (poly 0x1D, init 0xFF, final XOR 0xFF) over n bytes.
    static uint8_t crc8(const uint8_t* d, uint8_t n);

    // Transmit a full J1850 message (3-byte header + mode + payload). The CRC is
    // computed and appended internally. Returns true on success.
    static bool send(const uint8_t* msg, uint8_t len);

    // Wait up to timeoutMs for one inbound J1850 message. On success writes the
    // message WITHOUT the CRC into out[] (header + mode + payload) and returns its
    // length; the CRC is verified and stripped. Returns -1 on timeout, -2 on a
    // CRC/format error.
    static int  recv(uint8_t* out, uint8_t maxLen, uint32_t timeoutMs);

    // ---- Long frames (ECM map backup/restore, src/vpw/modules/ecm/vpw_ecm_map.*) -------------------------
    // J1850 limits a frame to 12 bytes, the original map protocol does not: the kernel download is 920 bytes (TX) and
    // each map block the ECM returns is 268 bytes (RX). The RMT RX path above holds ~15 bytes, so long frames are
    // received with an MCPWM capture channel (both edges, 80 MHz) on the same RX pin, into a heap ring buffer that
    // only exists between longRxBegin() and longRxEnd(). TX of any length goes through an RMT "simple encoder"
    // that generates the symbols on the fly. Outside a map job nothing here is active and the short-frame path
    // (send/recv) is unchanged.
    static bool longRxBegin();                 // allocate the ring + start the capture; false if not possible
    static void longRxEnd();                   // stop the capture, free the ring
    static bool longRxActive();
    // Transmit msg[0..len-1] (header + mode + payload, len <= 1024) + CRC. While the long RX is active our own
    // echo is not captured (the capture ignores edges until the RMT reports the frame done).
    static bool sendLong(const uint8_t* msg, uint16_t len);
    // Wait up to timeoutMs for one frame on the long RX. Same return convention as recv(): length without CRC,
    // -1 timeout, -2 CRC/format error, -3 long RX not active. Frames longer than maxLen are cut (CRC still checked).
    static int  recvLong(uint8_t* out, uint16_t maxLen, uint32_t timeoutMs);
    static uint32_t longRxOverflows();

    // Counters for the UI / diagnostics.
    static uint32_t txFrames();
    static uint32_t rxFrames();
    static uint32_t rxCrcErrors();
};
