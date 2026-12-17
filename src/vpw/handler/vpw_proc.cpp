/**
 * Copyright (C) 2026 Henzulea Daniel email: <zulea1@gmail.com>. SPDX-License-Identifier: GPL-3.0-or-later (see LICENSE).
 * @file vpw_proc.cpp
 * @brief Guided procedures on J1850-VPW (see vpw_proc.h): B-ABS brake bleed (front / rear) and
 *        "complete installation", replayed from OBDSTAR EN_DIAG.lib SPEFUNC 943648F60000 (SpcMode 0024).
 *
 * Every bus frame below is the OBDSTAR frame, byte for byte:
 *   enter      6C 28 F1 3C 01 | 0C 10 F1 3C 0F | 0C 10 F1 3C 10 | 0C 10 F1 3C 11
 *   step 0     3C 01, 3C 02, 27 01 (seed request only - no key is sent here, exactly as in the table)
 *   status     2A 01 21 FF FF FF FF FF          (the "2A21" ABS status block)
 *   outputs    AE 01 85 <solenoids> 00 00 <pump> 00
 *   end        0C 28 F1 AE 01 85 00 00 00 00 00 | 0C FE F1 20
 *   complete   27 01 / 27 02 (existing, tested unlock - VpwHandler::unlockVpw) then 14 (ClearDTC)
 *
 * WHAT IS NOT FROM OBDSTAR - the dwell times. The OBDSTAR table stores only the frame order; how long
 * the tool leaves each output state energized lives in its compiled code and could not be recovered.
 * Sent back-to-back the pump would run for a few tens of milliseconds, which bleeds nothing, so each
 * energized state is held for the VPW_BLEED_*_MS times below. While a state is held the SAME output
 * frame is re-sent every VPW_PROC_TICK_MS (so the output stays commanded even if the module times a
 * single device-control command out) and the status block is polled after it, exactly the
 * "output frame, then 2A0121" pairing of the table. These times are this firmware's own choice and
 * must be validated on a real motorcycle; they are deliberately short (pump motor: 4 s in the hold
 * phase, 10 s in the pumping phase) and are the only values to tune.
 *
 * Safety behaviour (all end in: all outputs OFF frame, end frames, procedure aborted):
 *   - brake lever/pedal released while it must be held  -> "Brake released during bleeding procedure!"
 *   - the browser stops polling during an energized phase (Wi-Fi lost, tab closed) -> abort
 *   - the ABS module stops answering                     -> abort
 *   - operator Cancel, page reload, module exit          -> abort
 *   - the same bleed is refused for 30 s after its pump ran (OBDSTAR: "do not repeat any single
 *     process without a 30 second cool-down period")
 */
#include "vpw_proc.h"
#include "vpw_handler.h"
#include "config.h"
#include <string.h>
#include <stdio.h>

// ---- tunables --------------------------------------------------------------
static const uint32_t VPW_BLEED_HOLD_RELEASE_MS = 2000;  // release solenoid + pump, lever held (OBDSTAR step 06 / 26)
static const uint32_t VPW_BLEED_HOLD_BOTH_MS    = 2000;  // apply+release + pump, lever held  (step 07 / 27)
static const uint32_t VPW_BLEED_HOLD_APPLY_MS   = 1000;  // apply solenoid, pump off          (step 08 / 28)
static const uint32_t VPW_BLEED_PUMP_RELEASE_MS = 5000;  // release + pump, operator pumping  (step 15.1 / 34)
static const uint32_t VPW_BLEED_PUMP_ONLY_MS    = 5000;  // pump only, operator pumping       (step 15.2 / 35)
static const uint32_t VPW_PROC_TICK_MS          = 250;   // output refresh + status poll cadence while energized
static const uint32_t VPW_PROC_UI_TIMEOUT_MS    = 3000;  // no /api/proc/live poll for this long while energized -> abort
static const uint32_t VPW_BLEED_COOLDOWN_MS     = 30000; // same bleed may not be repeated sooner (pump motor)
static const uint8_t  VPW_ABS_ADDR              = 0x28;
static const uint8_t  VPW_ECM_ADDR              = 0x10;

// ---- step table ------------------------------------------------------------
enum VKind : uint8_t {
    VK_INFO = 0,     // operator instruction -> Continue (gate "press"/"release" = wait for the brake switch)
    VK_CONFIRM,      // yes/no question; a = steps to advance on Yes, b = steps on No or a VNO_* code
    VK_ENTER,        // OBDSTAR SpcEnterCmd (4 link/ID frames)
    VK_STEP0,        // OBDSTAR SpcStep0Cmd01: 3C01, 3C02, 27 01
    VK_POLL,         // 2A 01 21 status read
    VK_OUT,          // AE 01 85 a 00 00 b 00 (+ status read); holdMs > 0 = keep energized that long
    VK_ENDCMD,       // OBDSTAR SpcEndCmd: all outputs off + 0C FE F1 20
    VK_UNLOCK_CLEAR, // 27 01 / 27 02 then 14 (ClearDTC)
    VK_DONE          // finished; text = result message
};
enum : uint8_t { VF_NONE = 0, VF_HELD = 1 };          // VF_HELD: the brake must stay applied during this step
enum : uint8_t { VNO_FAIL_CHECK = 0xFE,               // "No" -> abort with the OBDSTAR "check for incorrect ABS ECU..." text
                 VNO_NOT_COMPLETED = 0xFD,            // "No" -> stop, nothing cleared
                 VNO_NOT_FIRM = 0xFC };               // "No" -> continue, but finish with the "not firm" advice

struct VStep {
    uint8_t     kind;
    uint8_t     a;        // VK_OUT: solenoid mask (B3) | VK_CONFIRM: advance on Yes
    uint8_t     b;        // VK_OUT: pump byte (B6)     | VK_CONFIRM: advance on No / VNO_* code
    uint16_t    holdMs;   // VK_OUT only
    uint8_t     flags;
    const char *text;     // prompt, question, run message (VK_OUT with holdMs) or result (VK_DONE)
    const char *gate;     // VK_INFO: "press" / "release" / nullptr
};
struct VDef {
    const char  *id;
    const char  *name;
    bool         rear;        // which brake switch the gates/interlock watch
    bool         usesOutputs; // a bleed (drives AE outputs) vs. the completion step
    const VStep *steps;
    uint8_t      n;
};

static const char TXT_FAIL_CHECK[] =
    "Check for incorrect ABS ECU or ECU calibration, fluid leaks, defective pump, reversed lines, and defective solenoid valves.";

#define BLEED_STEPS(NAME, LEVER, SIDE, SOL_APPLY, SOL_RELEASE, SOL_BOTH)                                          \
static const VStep NAME[] = {                                                                                     \
    { VK_ENTER,   0, 0, 0, VF_NONE, nullptr, nullptr },                                                           \
    { VK_STEP0,   0, 0, 0, VF_NONE, nullptr, nullptr },                                                           \
    { VK_INFO,    0, 0, 0, VF_NONE, "Apply and hold the " LEVER ". Maintain steady pressure!", "press" },        \
    { VK_POLL,    0, 0, 0, VF_HELD, nullptr, nullptr },                                                           \
    { VK_OUT, SOL_RELEASE, 0xFF, (uint16_t)VPW_BLEED_HOLD_RELEASE_MS, VF_HELD,                                    \
      "Bleeding the " SIDE " circuit - the ABS pump and valves are energized. Keep holding the " LEVER ".", nullptr }, \
    { VK_OUT, SOL_BOTH,    0xFF, (uint16_t)VPW_BLEED_HOLD_BOTH_MS,    VF_HELD,                                    \
      "Bleeding the " SIDE " circuit - the ABS pump and valves are energized. Keep holding the " LEVER ".", nullptr }, \
    { VK_OUT, SOL_APPLY,   0x00, (uint16_t)VPW_BLEED_HOLD_APPLY_MS,   VF_HELD,                                    \
      "Bleeding the " SIDE " circuit - closing the valves. Keep holding the " LEVER ".", nullptr },              \
    { VK_OUT, 0x00,        0x00, 0, VF_NONE, nullptr, nullptr },                                                  \
    { VK_INFO,    0, 0, 0, VF_NONE, "Release the " LEVER ".", "release" },                                       \
    { VK_POLL,    0, 0, 0, VF_NONE, nullptr, nullptr },                                                           \
    { VK_CONFIRM, 1, VNO_FAIL_CHECK, 0, VF_NONE, "Did the " LEVER " collapse then push back to normal?", nullptr }, \
    { VK_INFO,    0, 0, 0, VF_NONE, "Next, you will be instructed to pump the " LEVER " while the ABS pump motor and solenoids are energized.", nullptr }, \
    { VK_INFO,    0, 0, 0, VF_NONE, "Pump the " LEVER " until instructed to stop. Start pumping, then press Continue.", nullptr }, \
    { VK_POLL,    0, 0, 0, VF_NONE, nullptr, nullptr },                                                           \
    { VK_OUT, SOL_RELEASE, 0xFF, (uint16_t)VPW_BLEED_PUMP_RELEASE_MS, VF_NONE,                                    \
      "ABS pump running - keep pumping the " LEVER " until instructed to stop.", nullptr },                      \
    { VK_OUT, 0x00,        0xFF, (uint16_t)VPW_BLEED_PUMP_ONLY_MS,    VF_NONE,                                    \
      "ABS pump running - keep pumping the " LEVER " until instructed to stop.", nullptr },                      \
    { VK_OUT, 0x00,        0x00, 0, VF_NONE, nullptr, nullptr },                                                  \
    { VK_INFO,    0, 0, 0, VF_NONE, "Stop pumping the " LEVER ".", nullptr },                                    \
    { VK_CONFIRM, 2, 1, 0, VF_NONE, "Were pulsations felt in the " LEVER " (pressure feedback) during the test?", nullptr }, \
    { VK_INFO,    0, 0, 0, VF_NONE, "Perform ANOTHER manual hydraulic " SIDE " brake bleed.", nullptr },         \
    { VK_INFO,    0, 0, 0, VF_NONE, "Apply the " LEVER " to check for firmness.", "press" },                     \
    { VK_POLL,    0, 0, 0, VF_NONE, nullptr, nullptr },                                                           \
    { VK_CONFIRM, 1, VNO_NOT_FIRM, 0, VF_NONE, "Is the " LEVER " firm?", nullptr },                              \
    { VK_ENDCMD,  0, 0, 0, VF_NONE, nullptr, nullptr },                                                           \
    { VK_DONE,    0, 0, 0, VF_NONE,                                                                               \
      "ABS " SIDE " bleed finished. Verify the master cylinder reservoir fluid level, then run \"ABS: complete installation\".", nullptr }, \
}

BLEED_STEPS(VPW_ABS_BLEED_FRONT, "FRONT BRAKE LEVER", "FRONT", 0x01, 0x02, 0x03);
BLEED_STEPS(VPW_ABS_BLEED_REAR,  "REAR BRAKE PEDAL",  "REAR",  0x10, 0x20, 0x30);

static const VStep VPW_ABS_COMPLETE[] = {
    { VK_ENTER,   0, 0, 0, VF_NONE, nullptr, nullptr },
    { VK_INFO,    0, 0, 0, VF_NONE, "Verify master cylinder reservoir fluid levels.", nullptr },
    { VK_CONFIRM, 1, VNO_NOT_COMPLETED, 0, VF_NONE, "Complete this ABS service procedure?", nullptr },
    { VK_UNLOCK_CLEAR, 0, 0, 0, VF_NONE, nullptr, nullptr },
    { VK_DONE,    0, 0, 0, VF_NONE, "ABS Service procedure completed.", nullptr },
};

#define VSTEPS_N(arr) ((uint8_t)(sizeof(arr) / sizeof((arr)[0])))
static const VDef VPW_PROCS[] = {
    { "vpw_abs_bleed_front", "ABS bleed - Front circuit",  false, true,  VPW_ABS_BLEED_FRONT, VSTEPS_N(VPW_ABS_BLEED_FRONT) },
    { "vpw_abs_bleed_rear",  "ABS bleed - Rear circuit",   true,  true,  VPW_ABS_BLEED_REAR,  VSTEPS_N(VPW_ABS_BLEED_REAR)  },
    { "vpw_abs_complete",    "ABS: complete installation", false, false, VPW_ABS_COMPLETE,    VSTEPS_N(VPW_ABS_COMPLETE)    },
};
static const uint8_t VPW_PROCS_N = (uint8_t)(sizeof(VPW_PROCS) / sizeof(VPW_PROCS[0]));

// ---- runtime state (one procedure at a time) -------------------------------
static const VDef *s_def = nullptr;
static bool     s_active = false, s_done = false, s_aborted = false;
static bool     s_running = false;          // an energized VK_OUT hold is in progress (driven by service())
static uint8_t  s_pos = 0;
static char     s_note[240] = {0};
static uint32_t s_holdUntilMs = 0, s_nextTickMs = 0, s_lastLiveMs = 0;
static uint8_t  s_status[6] = {0};          // last 2A21 data block (byte 0 = first byte after "6A 01")
static bool     s_statusValid = false;
static uint8_t  s_pollFails = 0, s_outFails = 0, s_releasedReads = 0;
static bool     s_pumpRan = false, s_notFirm = false;
static bool     s_devSkipped = false;       // Developer test mode let the procedure continue past a missing module reply
static uint32_t s_cooldownStartMs[2] = {0, 0};   // [0] front, [1] rear: when that bleed's pump last stopped
static bool     s_cooldownSet[2] = {false, false};

static const char *tag() { return s_def ? s_def->id : "-"; }

// Developer test mode (Settings > Developer test): a missing/negative module reply does not stop the
// procedure, so every pop-up can be stepped through on the bench. Remembered in s_devSkipped so the final
// message says plainly that the module did not answer. Never active unless the operator enabled the mode.
static bool devTolerate(const char *what) {
    if (!settings.devtest_enabled) return false;
    s_devSkipped = true;
    Serial.printf("[VPROC:%s] %s - ignored (Developer test mode)\n", tag(), what);
    return true;
}

// ---- bus helpers -----------------------------------------------------------
// 2A 01 21 FF FF FF FF FF -> 6A 01 <data...>. Falls back to the short 2A 01 21 form the data-stream
// reader uses if the padded OBDSTAR form gets no answer.
static bool pollStatus() {
    static const uint8_t padded[7] = { 0x01, 0x21, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };
    uint8_t resp[10]; uint8_t rlen = 0;
    bool ok = VpwHandler::rawFrameVpw(0x0C, VPW_ABS_ADDR, 0x2A, padded, sizeof(padded), resp, sizeof(resp), rlen, 200, 1) && rlen >= 6;
    if (!ok) ok = VpwHandler::rawFrameVpw(0x0C, VPW_ABS_ADDR, 0x2A, padded, 2, resp, sizeof(resp), rlen, 200, 1) && rlen >= 6;
    if (!ok) { s_pollFails++; return false; }
    s_pollFails = 0;
    memset(s_status, 0, sizeof(s_status));
    for (uint8_t i = 0; i + 1 < rlen && i < sizeof(s_status); i++) s_status[i] = resp[i + 1];   // skip the 0x01 sub-function echo
    s_statusValid = true;
    return true;
}
static bool brakeApplied()  { return s_def && s_def->rear ? (s_status[4] & 0x04) != 0 : (s_status[1] & 0x01) != 0; }
static bool motorFeedback() { return (s_status[3] & 0x10) != 0; }
static bool motorCommand()  { return (s_status[3] & 0x20) != 0; }
static bool absFailed()     { return (s_status[0] & 0x01) != 0; }

// AE 01 85 <solenoids> 00 00 <pump> 00
static bool sendOutput(uint8_t solenoids, uint8_t pump) {
    const uint8_t pl[7] = { 0x01, 0x85, solenoids, 0x00, 0x00, pump, 0x00 };
    uint8_t resp[6]; uint8_t rlen = 0;
    bool ok = VpwHandler::rawFrameVpw(0x0C, VPW_ABS_ADDR, 0xAE, pl, sizeof(pl), resp, sizeof(resp), rlen, 250, 1);
    if (pump && (ok || !settings.devtest_enabled)) s_pumpRan = true;   // dev test without a module: no pump ran, no cool-down
    if (ok) s_outFails = 0; else s_outFails++;
    return ok;
}

static void allOutputsOff() {
    for (uint8_t attempt = 0; attempt < 3; attempt++) if (sendOutput(0x00, 0x00)) break;
}

// OBDSTAR SpcEndCmd: 0C 28 F1 AE 01 85 00 00 00 00 00, then the broadcast 0C FE F1 20 (no reply expected).
static void sendEndCommands() {
    allOutputsOff();
    uint8_t resp[4]; uint8_t rlen = 0;
    VpwHandler::rawFrameVpw(0x0C, 0xFE, 0x20, nullptr, 0, resp, sizeof(resp), rlen, 25, 0);
    Serial.printf("[VPROC:%s] end: all outputs off + 0C FE F1 20\n", tag());
}

static void stampCooldown() {
    if (!s_def || !s_def->usesOutputs || !s_pumpRan) return;
    uint8_t side = s_def->rear ? 1 : 0;
    s_cooldownStartMs[side] = millis();
    s_cooldownSet[side] = true;
}

static void abortInternal(const char *message) {
    Serial.printf("[VPROC:%s] ABORT: %s\n", tag(), message ? message : "abort");
    if (s_active && s_def && s_def->usesOutputs) sendEndCommands();
    stampCooldown();
    s_running = false; s_active = false; s_aborted = true;
    snprintf(s_note, sizeof(s_note), "%s", message ? message : "Procedure stopped.");
}

// ---- JSON ------------------------------------------------------------------
static void jsonEscape(const char *in, char *out, size_t outLen) {
    size_t q = 0;
    for (const char *c = in ? in : ""; *c && q + 3 < outLen; c++) {
        if (*c == '"' || *c == '\\') out[q++] = '\\';
        out[q++] = *c;
    }
    out[q] = 0;
}

static void emit(char *out, size_t outLen) {
    if (!out || !outLen) return;
    const VStep *s = (s_def && s_pos < s_def->n) ? &s_def->steps[s_pos] : nullptr;
    const bool finished = s_done || s_aborted;
    const bool question = (!finished && !s_running && s && s->kind == VK_CONFIRM);
    const char *kind = s_aborted ? "abort" : (s_done ? "done" : (question ? "confirm" : "info"));
    const char *prompt = (finished || !s) ? s_note : ((s->text) ? s->text : "Working...");
    const char *gate = "";
    if (!finished) {
        if (s_running) gate = "run";
        else if (s && s->kind == VK_INFO && s->gate) gate = s->gate;
    }
    char pe[320];
    jsonEscape(prompt, pe, sizeof(pe));
    snprintf(out, outLen,
        "{\"ok\":true,\"proc\":\"%s\",\"active\":%s,\"done\":%s,\"aborted\":%s,\"kind\":\"%s\","
        "\"question\":%s,\"input\":false,\"field\":\"\",\"gate\":\"%s\",\"stage\":%u,\"total\":%u,"
        "\"prompt\":\"%s\",\"note\":\"\",\"telem\":\"\"}",
        s_def ? s_def->id : "", s_active ? "true" : "false", s_done ? "true" : "false", s_aborted ? "true" : "false",
        kind, question ? "true" : "false", gate, (unsigned)s_pos, (unsigned)(s_def ? s_def->n : 0), pe);
}

// ---- engine ----------------------------------------------------------------
// Start (or continue into) an energized hold for the VK_OUT step at s_pos.
static bool beginHold(const VStep &s) {
    if (!sendOutput(s.a, s.b) && !devTolerate("output command not acknowledged")) {
        abortInternal("The ABS module did not acknowledge the output command. Procedure stopped.");
        return false;
    }
    pollStatus();
    Serial.printf("[VPROC:%s] step %u: AE 01 85 %02X 00 00 %02X 00 held %u ms (motor cmd %d / feedback %d)\n",
                  tag(), (unsigned)s_pos, s.a, s.b, (unsigned)s.holdMs, motorCommand() ? 1 : 0, motorFeedback() ? 1 : 0);
    const uint32_t now = millis();
    s_running = true;
    s_holdUntilMs = now + s.holdMs;
    s_nextTickMs = now + VPW_PROC_TICK_MS;
    s_releasedReads = 0;
    return true;
}

// Execute steps forward from s_pos until an operator prompt, an energized hold, or the end.
static void advance() {
    while (s_def && s_active && s_pos < s_def->n) {
        const VStep &s = s_def->steps[s_pos];
        uint8_t resp[12]; uint8_t rlen = 0;

        switch (s.kind) {
        case VK_INFO:
        case VK_CONFIRM:
            Serial.printf("[VPROC:%s] step %u %s \"%s\"\n", tag(), (unsigned)s_pos, s.kind == VK_CONFIRM ? "ask:" : "info:", s.text);
            return;                                    // wait for the operator

        case VK_ENTER: {
            // OBDSTAR SpcEnterCmd, in order. Replies are informational (logged, never gate the flow).
            uint8_t pid = 0x01;
            bool a = VpwHandler::rawFrameVpw(0x6C, VPW_ABS_ADDR, 0x3C, &pid, 1, resp, sizeof(resp), rlen, 200, 1);
            bool e[3]; const uint8_t ecmPids[3] = { 0x0F, 0x10, 0x11 };
            for (uint8_t i = 0; i < 3; i++) e[i] = VpwHandler::rawFrameVpw(0x0C, VPW_ECM_ADDR, 0x3C, &ecmPids[i], 1, resp, sizeof(resp), rlen, 200, 1);
            Serial.printf("[VPROC:%s] enter: 6C 28 F1 3C 01 -> %s | ECM 3C 0F/10/11 -> %s/%s/%s\n", tag(),
                          a ? "OK" : "no reply", e[0] ? "OK" : "no reply", e[1] ? "OK" : "no reply", e[2] ? "OK" : "no reply");
            s_pos++;
            break;
        }

        case VK_STEP0: {
            uint8_t p1 = 0x01, p2 = 0x02;
            bool i1 = VpwHandler::rawFrameVpw(0x0C, VPW_ABS_ADDR, 0x3C, &p1, 1, resp, sizeof(resp), rlen, 200, 1);
            bool i2 = VpwHandler::rawFrameVpw(0x0C, VPW_ABS_ADDR, 0x3C, &p2, 1, resp, sizeof(resp), rlen, 200, 1);
            uint8_t sub = 0x01;
            bool sd = VpwHandler::rawFrameVpw(0x0C, VPW_ABS_ADDR, 0x27, &sub, 1, resp, sizeof(resp), rlen, 250, 1) && rlen >= 3;
            if (sd) Serial.printf("[VPROC:%s] step 0: 3C01 %s, 3C02 %s, 27 01 seed=0x%02X%02X (no key sent at this step)\n", tag(),
                                  i1 ? "OK" : "no reply", i2 ? "OK" : "no reply", resp[1], resp[2]);
            else    Serial.printf("[VPROC:%s] step 0: 3C01 %s, 3C02 %s, 27 01 no seed\n", tag(), i1 ? "OK" : "no reply", i2 ? "OK" : "no reply");
            if (!i1 && !i2 && !sd && !devTolerate("no response from the ABS module at step 0")) { abortInternal("No response from the ABS module. Check that the ignition is on and the ABS module is selected."); return; }
            s_pos++;
            break;
        }

        case VK_POLL: {
            bool ok = pollStatus();
            if (!ok) { ok = pollStatus(); }
            if (!ok && !devTolerate("status read got no response")) { abortInternal("No response from the ABS module (status read). Procedure stopped."); return; }
            if (ok) Serial.printf("[VPROC:%s] step %u: 2A0121 -> %02X %02X %02X %02X %02X %02X (brake %s, ABS failed %d)\n", tag(), (unsigned)s_pos,
                          s_status[0], s_status[1], s_status[2], s_status[3], s_status[4], s_status[5],
                          brakeApplied() ? "applied" : "released", absFailed() ? 1 : 0);
            if (ok && (s.flags & VF_HELD) && !brakeApplied()) {
                if (settings.devtest_enabled) Serial.printf("[VPROC:%s] brake not applied - ignored (Developer test mode)\n", tag());
                else { abortInternal("Brake released during bleeding procedure!"); return; }
            }
            s_pos++;
            break;
        }

        case VK_OUT:
            if (s.holdMs > 0) { beginHold(s); return; }          // service() finishes the hold and calls advance() again
            if (!sendOutput(s.a, s.b) && !devTolerate("output command not acknowledged")) { abortInternal("The ABS module did not acknowledge the output command. Procedure stopped."); return; }
            pollStatus();
            Serial.printf("[VPROC:%s] step %u: AE 01 85 %02X 00 00 %02X 00 (motor cmd %d / feedback %d)\n", tag(), (unsigned)s_pos,
                          s.a, s.b, motorCommand() ? 1 : 0, motorFeedback() ? 1 : 0);
            if (s.a == 0 && s.b == 0) stampCooldown();           // pump just stopped
            s_pos++;
            break;

        case VK_ENDCMD:
            sendEndCommands();
            stampCooldown();
            s_pos++;
            break;

        case VK_UNLOCK_CLEAR: {
            VpwSecResult sec = VpwHandler::unlockVpw(VPW_ABS_ADDR);
            Serial.printf("[VPROC:%s] 27 01 seed %s (0x%04X) -> 27 02 -> %s\n", tag(), sec.seedOk ? "OK" : "none", sec.seed,
                          sec.accepted ? "accepted" : "NOT accepted");
            if (!sec.seedOk && !devTolerate("no answer to the security request")) { abortInternal("The ABS module did not answer the security request. DTCs were not cleared."); return; }
            if (sec.seedOk && !sec.accepted && !devTolerate("security key rejected")) { abortInternal("The ABS module rejected the security key. DTCs were not cleared."); return; }
            bool cleared = (sec.seedOk && sec.accepted) ? VpwHandler::clearDtcVpw(VPW_ABS_ADDR) : false;   // never send ClearDTC without a real unlock
            Serial.printf("[VPROC:%s] 14 ClearDTC -> %s\n", tag(), cleared ? "OK" : "not done / no reply");
            if (!cleared && !devTolerate("DTC clear not confirmed")) { abortInternal("The ABS module did not confirm the DTC clear (mode 14)."); return; }
            s_pos++;
            break;
        }

        case VK_DONE:
            s_done = true; s_active = false;
            if (s_notFirm) snprintf(s_note, sizeof(s_note), "%s not firm: perform another manual hydraulic bleed, then repeat this procedure after a 30 second cool-down.",
                                    s_def->rear ? "REAR BRAKE PEDAL" : "FRONT BRAKE LEVER");
            else snprintf(s_note, sizeof(s_note), "%s", s.text ? s.text : "Procedure complete.");
            if (s_devSkipped) snprintf(s_note, sizeof(s_note), "DEVELOPER TEST: the ABS module did not answer one or more commands - nothing was verified on the motorcycle.");
            Serial.printf("[VPROC:%s] ============ DONE ============\n", tag());
            return;
        }
    }
}

// ---- public API ------------------------------------------------------------
bool VpwProc::isActive() { return s_active; }

bool VpwProc::knows(const char *id) {
    if (!id) return false;
    for (uint8_t i = 0; i < VPW_PROCS_N; i++) if (strcmp(VPW_PROCS[i].id, id) == 0) return true;
    return false;
}

bool VpwProc::start(const char *id, char *out, size_t outLen) {
    const VDef *def = nullptr;
    for (uint8_t i = 0; id && i < VPW_PROCS_N; i++) if (strcmp(VPW_PROCS[i].id, id) == 0) def = &VPW_PROCS[i];
    if (!def) { snprintf(out, outLen, "{\"ok\":false,\"note\":\"unknown procedure\"}"); return false; }
    if (s_active) abortInternal("A new procedure was started.");

    s_def = def; s_pos = 0;
    s_done = false; s_aborted = false; s_running = false; s_active = false;
    s_note[0] = 0; s_statusValid = false; s_pollFails = 0; s_outFails = 0; s_releasedReads = 0;
    s_pumpRan = false; s_notFirm = false; s_devSkipped = false;
    Serial.printf("[VPROC:%s] ============ START: %s ============\n", def->id, def->name);

    if (def->usesOutputs) {
        const uint8_t side = def->rear ? 1 : 0;
        const uint32_t since = (uint32_t)(millis() - s_cooldownStartMs[side]);
        if (s_cooldownSet[side] && since < VPW_BLEED_COOLDOWN_MS) {
            s_aborted = true;
            snprintf(s_note, sizeof(s_note), "Cool-down: wait %u more seconds before repeating this bleed (ABS pump motor protection).",
                     (unsigned)((VPW_BLEED_COOLDOWN_MS - since + 999) / 1000));
            Serial.printf("[VPROC:%s] refused: %s\n", def->id, s_note);
            emit(out, outLen);
            return false;
        }
    }
    s_active = true;
    s_lastLiveMs = millis();
    advance();
    emit(out, outLen);
    return true;
}

bool VpwProc::step(int answer, char *out, size_t outLen) {
    // "Continue (debug)" during an automatic (outputs energized) phase: Developer test mode only. Ends the
    // current hold at once and moves on - the step table always finishes each energized sequence with its
    // own all-outputs-off frame, so nothing is left driven.
    if (s_def && s_active && s_running && answer == 3 && settings.devtest_enabled) {
        Serial.printf("[VPROC:%s] step %u hold skipped (Developer test mode)\n", tag(), (unsigned)s_pos);
        s_running = false;
        s_pos++;
        s_lastLiveMs = millis();
        advance();
        emit(out, outLen);
        return true;
    }
    if (!s_def || !s_active || s_done || s_aborted || s_running || answer == 2) { emit(out, outLen); return false; }
    const VStep &cur = s_def->steps[s_pos];

    if (cur.kind == VK_CONFIRM) {
        const bool yes = (answer != 0);
        Serial.printf("[VPROC:%s] step %u answer: %s\n", tag(), (unsigned)s_pos, yes ? "YES" : "NO");
        if (yes) s_pos = (uint8_t)(s_pos + cur.a);
        else if (cur.b == VNO_FAIL_CHECK)    { abortInternal(TXT_FAIL_CHECK); emit(out, outLen); return false; }
        else if (cur.b == VNO_NOT_COMPLETED) { abortInternal("ABS service procedure not completed - DTCs were not cleared."); emit(out, outLen); return false; }
        else if (cur.b == VNO_NOT_FIRM)      { s_notFirm = true; s_pos++; }
        else s_pos = (uint8_t)(s_pos + cur.b);
    } else if (cur.kind == VK_INFO) {
        if (answer == 0) { abortInternal("Bleeding procedure was interrupted by user."); emit(out, outLen); return false; }
        s_pos++;
    }
    s_lastLiveMs = millis();
    advance();
    emit(out, outLen);
    return true;
}

void VpwProc::abort(const char *reason, char *out, size_t outLen) {
    (void)reason;
    if (s_active) abortInternal((s_def && s_def->usesOutputs) ? "Bleeding procedure was interrupted by user." : "Procedure was interrupted by user.");
    if (out && outLen) emit(out, outLen);
}

void VpwProc::failsafe(const char *reason) {
    if (!s_active) return;
    Serial.printf("[VPROC:%s] failsafe (%s)\n", tag(), reason ? reason : "-");
    abortInternal("Procedure stopped: the page was left while it was running.");
}

void VpwProc::service() {
    if (!s_active || !s_running || !s_def) return;
    const uint32_t now = millis();

    if ((uint32_t)(now - s_lastLiveMs) > VPW_PROC_UI_TIMEOUT_MS) {
        abortInternal("Procedure stopped: connection to the browser was lost while the ABS outputs were energized.");
        return;
    }
    if ((int32_t)(now - s_nextTickMs) < 0) return;
    s_nextTickMs = now + VPW_PROC_TICK_MS;

    const VStep &s = s_def->steps[s_pos];
    if ((int32_t)(now - s_holdUntilMs) >= 0) {       // this state's time is up -> next step
        s_running = false;
        s_pos++;
        advance();                                    // next VK_OUT sends its own frame; a prompt ends the run
        return;
    }
    // Still holding: keep the output commanded, then read the status block (frame pair of the table).
    sendOutput(s.a, s.b);
    pollStatus();
    if (s_outFails >= 3 || s_pollFails >= 3) {
        if (devTolerate("ABS module not responding during the hold")) { s_outFails = 0; s_pollFails = 0; }
        else { abortInternal("The ABS module stopped responding. Procedure stopped."); return; }
    }
    if ((s.flags & VF_HELD) && s_statusValid && s_pollFails == 0) {
        s_releasedReads = brakeApplied() ? 0 : (uint8_t)(s_releasedReads + 1);
        if (s_releasedReads >= 2 && !settings.devtest_enabled) abortInternal("Brake released during bleeding procedure!");
    }
}

bool VpwProc::liveJson(char *out, size_t outLen) {
    if (!out || !outLen) return false;
    if (!s_active || !s_def) { snprintf(out, outLen, "{\"ok\":false,\"mc_kpa\":-1,\"sw\":-1,\"run\":false}"); return false; }
    s_lastLiveMs = millis();
    // While a press/release prompt waits, this poll IS the status read (OBDSTAR reads 2A0121 at those
    // steps). During an energized run service() already polls - no extra bus traffic here.
    if (!s_running) {
        const VStep &s = s_def->steps[s_pos];
        if (s.kind == VK_INFO && s.gate) pollStatus();
    }
    int32_t left = s_running ? (int32_t)(s_holdUntilMs - millis()) : 0;
    if (left < 0) left = 0;
    snprintf(out, outLen,
             "{\"ok\":true,\"mc_kpa\":-1,\"sw\":%d,\"side\":\"%s\",\"pump\":%d,\"motor_cmd\":%d,\"abs_fail\":%d,\"run\":%s,\"left_ms\":%ld}",
             s_statusValid ? (brakeApplied() ? 1 : 0) : -1, s_def->rear ? "rear" : "front",
             (s_statusValid && motorFeedback()) ? 1 : 0, (s_statusValid && motorCommand()) ? 1 : 0,
             (s_statusValid && absFailed()) ? 1 : 0, s_running ? "true" : "false", (long)left);
    return true;
}
