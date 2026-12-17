/**
 * ============================================================================
 * File      : src/common/elm_server.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2)
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * Version   : see FIRMWARE_VERSION_STR / FIRMWARE_BUILD_NUM_STR in src/common/config.h
 * ============================================================================
 * ELM327-compatible TCP server (Wi-Fi OBD apps: Torque, Car Scanner, OBD Auto Doctor, ...).
 *
 * The device has two mutually exclusive modes, switched BY HAND with the ELM327 OFF | ON control
 * (web UI main screen and ELM327 view; settings.elm_enabled, NVS key "elm_en", default OFF,
 * no reboot needed, kept across reboots):
 *
 *   Web UI mode (OFF)  - the normal diagnostic UI. Nothing listens on the ELM port, so an OBD app
 *                        cannot connect and never interferes with the UI.
 *   ELM327 mode (ON)   - the device behaves as an ELM327 adapter. The web UI keeps its header
 *                        (status, firmware update, settings) and shows the ELM327 view with the
 *                        same OFF | ON control; the system routes keep working and every
 *                        diagnostic route answers 503 "elm327_mode".
 *                        Entering the mode runs MainWebServer::enterElmMode() (WebSockets closed
 *                        with the actuator fail-safe, live stream and TesterPresent stopped) and
 *                        is refused while an ECM map backup/restore, a guided procedure or a VPW
 *                        bench TX loop is running. Switching OFF drops the client and closes the port.
 *
 *  - TCP port ELM_TCP_PORT (35000, the usual Wi-Fi ELM327 port), at the device's IP
 *    (192.168.4.1 in AP mode, the router-assigned address in STA mode; Wi-Fi mode is not changed).
 *  - Exactly ONE client. While it is connected, any further connection is accepted and closed
 *    at once (counted in "rejected").
 *  - Dead clients are dropped by TCP keepalive (idle 10 s, 3 probes 5 s apart) and by an
 *    inactivity timeout (ELM_IDLE_TIMEOUT_MS without a single received byte). The mode stays ON.
 *  - Runs entirely in the Arduino loop task (polled, non-blocking sockets): no extra FreeRTOS task
 *    and no extra stack. Bus requests go through UdsHandler::rawTransaction() (CAN, under the
 *    UDS bus lock) and VpwHandler::rawFramesVpw() (VPW, under the VPW bus mutex), so they are
 *    serialized with every other diagnostic function; a request that cannot get the lock within
 *    ELM_BUS_LOCK_WAIT_MS answers "BUS BUSY".
 *
 * Adapter protocols (v21 b07): the same server, socket and buffers also serve GVRET (TCP 23, plus
 * a UDP discovery broadcast on 17222) and SLCAN (TCP 3333) - see can_adapters.h. Exactly one
 * protocol runs at a time (settings.adapter_proto, chosen in the web UI); switching protocol drops
 * the client and reopens the listening socket on the other port. GVRET and SLCAN are CAN only and
 * stream every received frame. settings.adapter_uds_filter (default ON) lets only the UDS IDs
 * 0x7DF..0x7FF through, in both directions, for all three protocols.
 * ============================================================================
 */
#pragma once

#include <Arduino.h>

static const uint16_t ELM_TCP_PORT          = 35000;   // ELM327 (the usual Wi-Fi ELM327 port)
static const uint16_t GVRET_TCP_PORT        = 23;      // GVRET (the port SavvyCAN connects to)
static const uint16_t GVRET_UDP_PORT        = 17222;   // GVRET discovery broadcast (SavvyCAN lists the senders)
static const uint16_t SLCAN_TCP_PORT        = 3333;    // SLCAN / LAWICEL (no standard port; python-can socket://ip:3333)
static const uint32_t ELM_IDLE_TIMEOUT_MS   = 60000;   // no byte from the client for this long -> disconnect
static const uint32_t ELM_BUS_LOCK_WAIT_MS  = 300;     // max wait for the CAN/VPW bus lock per request

class ElmServer {
public:
    static void begin();                       // init; opens the listening socket if settings.elm_enabled (after Wi-Fi is up)
    static void setEnabled(bool enabled);      // mode switch: open / close the listening socket (OFF drops a connected client)
    static const char *busyReason();           // non-null: why ELM327 mode cannot be entered right now
    static void service();                     // call from loop(): accept / read / timeouts
    static bool isActive();                    // a client is connected
    static void requestDisconnect();           // POST /api/elm/disconnect: drop the client, stay in ELM327 mode
    static void statusJson(char *buf, size_t len);
    static void filterChanged();               // settings.adapter_uds_filter was switched
    static const char *protoName();            // "ELM327" / "GVRET" / "SLCAN" (the serving protocol, else the selected one)
    static uint16_t port();                    // TCP port of that protocol
};
