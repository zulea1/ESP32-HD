/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_proc.h
 * @brief Guided (step-by-step, operator-prompted) procedures on J1850-VPW.
 *
 * The VPW counterpart of the CAN-only ProcRunner (src/common/proc_runner.*). It is a separate engine
 * on purpose: nothing in the CAN/UDS guided-procedure code is touched or shared. It speaks the same
 * JSON contract on the same /api/proc/... routes (the web server dispatches by active bus), so the Web
 * UI's existing procedure pop-up drives it unchanged apart from two VPW-specific additions:
 *   - gate "run"  : an automatic phase (ABS outputs energized) is in progress; the UI only shows the
 *                   message + Cancel and polls /api/proc/live until "run" turns false.
 *   - live "sw"   : the brake-switch state (VPW ABS has no pressure sensor read-out; the press/release
 *                   gates use the 2A21 brake-switch bit instead of master-cylinder pressure).
 *
 * Procedures (B-ABS module, ECU 0x28), all taken from OBDSTAR EN_DIAG.lib SPEFUNC key 943648F60000
 * (SpcMode 0024), frame by frame:
 *   vpw_abs_bleed_front  - FRONT circuit bleed (OBDSTAR steps 0-21 + SpcEndCmd)
 *   vpw_abs_bleed_rear   - REAR circuit bleed  (OBDSTAR steps 22-41 + SpcEndCmd)
 *   vpw_abs_complete     - complete the ABS service: SecurityAccess + ClearDTC (steps 42-45)
 */
#pragma once
#include <Arduino.h>

class VpwProc {
public:
    static bool knows(const char *id);                       // is this a VPW procedure id?
    static bool start(const char *id, char *out, size_t outLen);
    // answer: 1 = Continue/Yes, 0 = No (on a question) or operator stop (on a prompt),
    //         2 = "just give me the current state" (sent by the UI when an automatic phase finished).
    static bool step(int answer, char *out, size_t outLen);
    static void abort(const char *reason, char *out, size_t outLen);
    static bool liveJson(char *out, size_t outLen);
    static bool isActive();
    // Call from the main loop: drives the automatic (outputs-energized) phases, re-sending the output
    // frame and polling the ABS status at a fixed cadence, and enforces the safety aborts.
    static void service();
    // De-energize everything and end any running procedure (page reload, module exit, bus switch).
    static void failsafe(const char *reason);
};
