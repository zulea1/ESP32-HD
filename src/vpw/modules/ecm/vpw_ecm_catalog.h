#pragma once
#include "vpw_catalog_types.h"

// ============================================================================
// VPW ECM (Electronic Fuel Injection / Engine Control Module) - 0x0CF110
// Older Harley-Davidson Delphi J1850-VPW bike. This is a DIFFERENT vehicle than
// the CAN ECM (src/can/modules/ecm) - its own data stream, actuators, special
// functions and identity, extracted EXACTLY from the OBDSTAR A-EFI profile
// (MODULECONFIG_MOTOCYCLE_A-EFI, DS 8F0B8C, ACT 645EF8, SPEFUNC 9425A0). Nothing
// here is shared with the CAN side.
// ============================================================================

// ---- Live data stream: PROFILE-SELECTED. The 24 A-EFI DS layouts live in vpw_ecm_profiles.h
//      (generated from OBDSTAR). The active one is chosen per VpwStore profile index; see vpwDsFor().
// ---- Identity reads (OBDSTAR A-EFI INFO 8F087C: 3C01/02 Part, 3C03/04, 3C0F/10/11 VIN) ----
static const VpwInfoItem VPW_INFO_ECM[] = {
  { "Parts Number", 0x3C, 0x01, (uint8_t)'P' },
  { "Parts Number", 0x3C, 0x02, (uint8_t)'P' },
  { "Calibration ID", 0x3C, 0x03, (uint8_t)'C' },
  { "Calibration ID", 0x3C, 0x04, (uint8_t)'C' },
  { "Vehicle identification number (VIN)", 0x3C, 0x0F, (uint8_t)'V' },
  { "Vehicle identification number (VIN)", 0x3C, 0x10, (uint8_t)'V' },
  { "Vehicle identification number (VIN)", 0x3C, 0x11, (uint8_t)'V' },
};
// ---- Actuators (OBDSTAR A-EFI ACT 645EF8). [01]/[03]/[04]/[05] gate on ActEnterExpress
//      64638CF50101 (2A11 byte2*256+byte3 >= 150); [02] idle has no precondition. ----
// VPW ECM actuators are PROFILE-SELECTED (OBDSTAR A-EFI group EF):
//   rich profiles (Touring/Softail, ACT 645EF8) = 5 actuators;
//   DEFAULT/Dyna profile (ACT 645F70)          = 2 actuators (gear/shift solenoids only).
// Idle speed control (645EF8F50201) wire<->display calibration: OBDSTAR's ValueChanged=8,
// CmdValueChanged=1 (1 wire count = 8 rpm), InitCmd=125/InitValue=1000 (125*8=1000, confirming the
// scale), ValueMin=792/ValueMax=1208 (wire 99/151). A linear 2-point table is exact here; this was
// previously missing (ncal=0, i.e. the raw rpm value was being sent on the wire unconverted).
static const VpwActCal VPW_ECM_IDLE_CAL[] = { {99,792}, {151,1208} };
// on[]/off[] are the EXACT OBDSTAR A-EFI ACT 645EF8 frames (EN_DIAG.lib
// MODULECONFIG_MOTORCYCLE_OBDSTARACT key 645EF8F50000), one leading 0xAE mode byte + payload:
//   [01] Main relay  ActMode=0002 on/off: ActValueMaxCmd=AE012020 (ON) / ActValueMinCmd=AE012000 (OFF)
//   [02] Idle control ActMode=0005 adjust: ActValueCmd=AE0420## , wire=rpm/8 (InitCmd 0x7D=125 -> 1000rpm,
//        ValueMin 792=wire0x63, ValueMax 1208=wire0x97), ValueChanged=8/CmdValueChanged=1
//   [03] Gear box    ActMode=0001 pulse: ActCmd04=AE0480 (fire) / ActCmd05=AE0480,AE00 (end->global clear)
//   [04] Fan start   ActMode=0002 on/off: ActValueMaxCmd=AE014040 (ON) / ActValueMinCmd=AE014000 (OFF)
//   [05] Fuel pump   ActMode=0001 pulse: ActCmd04=AE012000,AE012020 (fire; on-state AE012020) /
//        ActCmd05=AE012000 (end). (Shares the AE0120 relay bit with Main relay - same physical circuit;
//        the real tool/emulator tells them apart by the open actuator menu, not by the frame alone.)
// Pulse items (kind=1) use off[] as the OBDSTAR "end" frame: Gear box ends with the global clear
// AE00000000 (all device control -> back to ECU); Fuel pump ends with AE012000.
static const VpwActDef VPW_ACT_ECM_5[] = {   // 645EF8 - Touring / Softail
  { "Main relay", 0x01, 2, 8, {0xAE,0x01,0x20,0x20,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Idle speed control", 0x02, 5, 8, {0xAE,0x04,0x20,0x7D,0x00,0x00,0x00,0x00}, 8, {0xAE,0x04,0x20,0x7D,0x00,0x00,0x00,0x00}, 0x03, 792, 1208, 2, VPW_ECM_IDLE_CAL, "rpm" },
  { "Gear box in neutral", 0x03, 1, 8, {0xAE,0x04,0x80,0x00,0x00,0x00,0x00,0x00}, 8, {0xAE,0x00,0x00,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Fan start", 0x04, 2, 8, {0xAE,0x01,0x40,0x40,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x40,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Fuel pump", 0x05, 1, 8, {0xAE,0x01,0x20,0x20,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};
static const VpwActDef VPW_ACT_ECM_2[] = {   // 645F70 - Dyna / DEFAULT (gear/shift solenoids)
  { "Gear box in neutral 1", 0x01, 1, 8, {0xAE,0x01,0x02,0x00,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x00,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Gear box in neutral 2", 0x02, 1, 8, {0xAE,0x01,0x01,0x00,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x00,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};
// Backward-compatible alias (VPW_MODULES default = rich set).
#define VPW_ACT_ECM VPW_ACT_ECM_5
// Profile 0 (VPW_ECM_PROFILES[0]) is the DEFAULT/Dyna layout -> 2 actuators; all others -> 5.
static inline const VpwActDef* vpwEcmActFor(uint8_t prof, uint8_t& n){
  if(prof==0){ n=2; return VPW_ACT_ECM_2; }
  n=5; return VPW_ACT_ECM_5;
}
// ---- Special-function toggle option sets (block 0x16, OBDSTAR profile 9425A0) ----
static const VpwSpeOpt VPW_ECM_ONOFF[] = { {"Disable",0}, {"Enable",1} };   // byte bit 0x01
static const VpwSpeOpt VPW_ECM_EITMS[] = { {"Disable",0}, {"Enable",4} };   // byte2 bit 0x04
static const VpwSpeOpt VPW_ECM_ACR[]   = { {"Disable",0}, {"Enable",3} };   // byte5 value 0/3
// "Idle speed adjustment" (cmd_pid 0x0C, direct byte value) is NOT a linear scale - OBDSTAR's own
// decode formula (EN_DIAG.lib ExpressTable keys 9425A0F6000A/F6000B, identical text, used for both
// the read-back and the "new value" display) is a stepped, two-branch piecewise function of the raw
// wire byte x1:
//   x1==0            -> 1000
//   x1 in 1..127      -> 1000 + (x1/5)*40 + {0,10,20,24,32}[x1%5]   (integer division)
//   x1==0x83 (131)    -> 0
//   x1 in 132..255     ->        ((x1-0x83)/5)*40 + {0,10,20,24,32}[(x1-0x83)%5]
//   x1 in 128..130 (0x80-0x82) -> not defined by OBDSTAR (falls to its own error marker)
// Reproduced verbatim here (not simplified/linearized) since it is genuinely non-monotonic across
// the two branches. VPW_ECM_IDLE_STEP turns a step mod 5 into the +10/+20/+24/+32 OBDSTAR adds.
static const int16_t VPW_ECM_IDLE_STEP[5] = { 0, 10, 20, 24, 32 };
static inline int32_t vpwEcmIdleWireToRpm(uint8_t x1) {
  if (x1 == 0) return 1000;
  if (x1 < 0x80) return 1000 + (int32_t)(x1 / 5) * 40 + VPW_ECM_IDLE_STEP[x1 % 5];
  if (x1 == 0x83) return 0;
  if (x1 > 0x83) {
    uint8_t d = (uint8_t)(x1 - 0x83);
    return (int32_t)(d / 5) * 40 + VPW_ECM_IDLE_STEP[d % 5];
  }
  return -1;   // 0x80-0x82: OBDSTAR itself has no value here
}
// Inverse: OBDSTAR's formula above isn't algebraically invertible (two branches, integer-division
// steps), so find the wire byte whose forward-decoded rpm is closest to the requested one - exact
// whenever the target rpm is one the formula can actually produce (which, for the catalog's own
// 800-1200 vmin/vmax, it always is), and the nearest achievable step otherwise. 256 iterations is
// nothing on an ESP32 and this only runs when the operator applies a new idle target.
static inline uint8_t vpwEcmIdleRpmToWire(int16_t rpm) {
  uint8_t best = 0; int32_t bestDiff = 0x7FFFFFFF;
  for (int x = 0; x <= 0xFF; x++) {
    int32_t y = vpwEcmIdleWireToRpm((uint8_t)x);
    if (y < 0) continue;
    int32_t diff = y - rpm; if (diff < 0) diff = -diff;
    if (diff < bestDiff) { bestDiff = diff; best = (uint8_t)x; }
  }
  return best;
}
// ---- Special functions (OBDSTAR SPEFUNC 9425A0). Menu [0N] <-> label F60{0N}; SpcPos counts the
//      2-byte 3C/3B header (block byte = SpcPos-2):
//      [02] Servomotor byte0 0x01  [03] Cruise byte4 0x01  [04] EITMS byte2 0x04
//      [05] ACR byte5 {0,3}        [06] Side Stand byte2 0x01
//   name, menu, SpcMode, secure, cmd_mode, cmd_pid, spc_pos, kind, vmin, vmax, nopt, opts, unit, def, wmask
static const VpwSpeDef VPW_SPE_ECM[] = {
  { "Idle speed adjustment",            0x01, 0x0027, 1, 0x3B, 0x0C, 0xFF, 1, 800, 1200, 0, nullptr,       "rpm", 960, 0x00 },
  { "Servomotor Exhaust flap",          0x02, 0x0019, 1, 0x3B, 0x16, 2,    2, 0,   0,    2, VPW_ECM_ONOFF, nullptr, 1, 0x01 },
  { "Cruise control",                   0x03, 0x0019, 1, 0x3B, 0x16, 6,    2, 0,   0,    2, VPW_ECM_ONOFF, nullptr, 1, 0x01 },
  { "EITMS",                            0x04, 0x0019, 1, 0x3B, 0x16, 4,    2, 0,   0,    2, VPW_ECM_EITMS, nullptr, 4, 0x04 },
  { "Automatic Compression Release",    0x05, 0x0019, 1, 0x3B, 0x16, 7,    2, 0,   0,    2, VPW_ECM_ACR,   nullptr, 3, 0x03 },
  { "Side Stand Switch",                0x06, 0x0019, 1, 0x3B, 0x16, 4,    2, 0,   0,    2, VPW_ECM_ONOFF, nullptr, 1, 0x01 },
  { "Module Replacement",               0x07, 0x0027, 1, 0x3B, 0x1F, 0xFF, 0, 0,   0,    0, nullptr,       nullptr, 0, 0x00 },
  { "AFV reset",                        0x08, 0x0018, 1, 0x3B, 0x1E, 0xFF, 0, 0,   0,    0, nullptr,       nullptr, 0, 0x00 }, // OBDSTAR 3B1E01
  { "Vehicle Speed Sensor Calibration", 0x09, 0x0005, 1, 0x3B, 0x15, 0xFF, 1, 500, 5000, 0, nullptr,       "p/mi", 2000, 0x00 }, // numeric value in spe_value (range > 1 byte)
  { "VIN Write",                        0x0A, 0x0050, 1, 0x3B, 0x0F, 0xFF, 0, 0,   0,    0, nullptr,       nullptr, 0, 0x00 },
};
