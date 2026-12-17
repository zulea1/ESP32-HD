#pragma once
#include "vpw_catalog_types.h"

// BCM/TSSM (0x0CF140) J1850 catalog.
static const VpwDsItem VPW_DS_TSSM[] = {
  { "Button left turn signal indicators", "", 0x2A, 0x11, 2, 0, 0xFF, 0x80, 1.0f, 0.0f },
  { "Button right turn signal indicators", "", 0x2A, 0x11, 2, 0, 0xFF, 0x40, 1.0f, 0.0f },
  { "Lamp Turn Signal Left", "", 0x2A, 0x11, 2, 3, 0xFF, 0x02, 1.0f, 0.0f },
  { "Lamp Turn Signal Right", "", 0x2A, 0x11, 2, 3, 0xFF, 0x01, 1.0f, 0.0f },
  { "Key", "", 0x2A, 0x11, 2, 0, 0xFF, 0x20, 1.0f, 0.0f },
  // ABS Safety lamp <-> Alarm system served-bit swap: the real tester reads them reversed vs the DB
  // TextTable, so serve ABS Safety lamp at byte3/0x40 and Alarm system at byte0/0x10 to match the tester.
  { "ABS Safety lamp", "", 0x2A, 0x11, 2, 3, 0xFF, 0x40, 1.0f, 0.0f },
  { "Alarm", "", 0x2A, 0x11, 2, 3, 0xFF, 0x80, 1.0f, 0.0f },
  { "Alarm system", "", 0x2A, 0x11, 2, 0, 0xFF, 0x10, 1.0f, 0.0f },
  { "Auto Arming", "", 0x3C, 0x07, 2, 2, 0xFF, 0x02, 1.0f, 0.0f },
  { "Sidecar", "", 0x3C, 0x07, 2, 2, 0xFF, 0x01, 1.0f, 0.0f },
  { "Warn Alarm Sensitiv", "", 0x3C, 0x07, 3, 0, 0xFF, 0x00, 1.0f, 0.0f },
  { "Storage Mode Time", "", 0x3C, 0x07, 3, 1, 0xFF, 0x00, 1.0f, 0.0f },
};
static const VpwInfoItem VPW_INFO_TSSM[] = {
  { "Parts Number", 0x3C, 0x01, (uint8_t)'P' },
  { "Parts Number", 0x3C, 0x02, (uint8_t)'P' },
  { "Calibration ID", 0x2A, 0x1A, (uint8_t)'C' },
  { "Calibration ID", 0x3C, 0x03, (uint8_t)'C' },
  { "Calibration ID", 0x3C, 0x04, (uint8_t)'C' },
  { "Serial number", 0x3C, 0x05, (uint8_t)'P' },
};
static const VpwActDef VPW_ACT_TSSM[] = {
  { "Security Lamp", 0x01, 2, 8, {0xAE,0x01,0x20,0x20,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Lamp Turn Signal Left", 0x02, 2, 8, {0xAE,0x01,0x08,0x08,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x08,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Lamp Turn Signal Right", 0x03, 2, 8, {0xAE,0x01,0x10,0x10,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x10,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Starter Enable", 0x04, 2, 8, {0xAE,0x01,0x02,0x02,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x02,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};
// Option sets for TSSM configuration special functions - EXACT OBDSTAR SpcChangeText lists.
static const VpwSpeOpt VPW_TSSM_SENSE[]   = { {"Extremely Low",0}, {"Low",1}, {"Medium",2}, {"High",3} };
static const VpwSpeOpt VPW_TSSM_STORAGE[] = { {"---",0}, {"10 days",1}, {"20 days",2}, {"60 days",3}, {"infinite",4} };
// Auto Arming (bit 0x02) and PIN change (bit 0x01) share byte 2 of the 3B07 block via read-modify-write
// (OBDSTAR SPCWriteValueExpress). Option values are the masked bit so wmask keeps them independent.
static const VpwSpeOpt VPW_TSSM_ARMING[]  = { {"on",2}, {"off",0} };
static const VpwSpeOpt VPW_TSSM_YESNO[]   = { {"Yes",1}, {"No",0} };
static const VpwSpeOpt VPW_TSSM_ONOFF[]   = { {"Disable",0}, {"Enable",1} };
// TSSM special functions - EXACT mirror of OBDSTAR J1850-VPW profile 9432D4
// (MODULECONFIG_MOTORCYCLE_OBDSTARSPEFUNC[9432D4F60000]). The alarm config items share the
// 3B07 block; spc_pos is the OBDSTAR SpcPos. The trailing items are the profile's secured
// PIN/key-FOB actions (unlabeled text in the OBDSTAR DB; named here by their security mode).
//   name, menu, SpcMode, secure, cmd_mode, cmd_pid, spc_pos, kind, vmin, vmax, nopt, opts, unit, def
static const VpwSpeDef VPW_SPE_TSSM[] = {
  { "Warn Alarm Sensitiv", 0x01, 0x0019, 0, 0x3B, 0x07, 2,    2, 0, 0, 4, VPW_TSSM_SENSE,   nullptr, 2, 0x00 }, // [01] byte0 enum
  { "storage Mode Time",   0x02, 0x0019, 0, 0x3B, 0x07, 3,    2, 0, 0, 5, VPW_TSSM_STORAGE, nullptr, 1, 0x00 }, // [02] byte1 enum
  { "Auto Arming",         0x03, 0x0019, 0, 0x3B, 0x07, 4,    2, 0, 0, 2, VPW_TSSM_ARMING,  nullptr, 2, 0x02 }, // [03] byte2 bit0x02
  { "PIN read/change",     0x04, 0x0019, 0, 0x3B, 0x07, 4,    2, 0, 0, 2, VPW_TSSM_YESNO,   nullptr, 0, 0x01 }, // [04] byte2 bit0x01
  { "Key learn",           0x05, 0x0015, 0, 0x00, 0x00, 0xFF, 0, 0, 0, 0, nullptr,         nullptr, 0, 0x00 }, // [05] action
  { "Key FOB erase all",   0x06, 0x0018, 0, 0x00, 0x00, 0xFF, 0, 0, 0, 0, nullptr,         nullptr, 0, 0x00 }, // [06] action
  { "PIN read",            0x07, 0x0016, 0, 0x00, 0x00, 0xFF, 0, 0, 0, 0, nullptr,         nullptr, 0, 0x00 }, // [07] action
  { "Key FOB assignment",  0x08, 0x0016, 0, 0x3B, 0x70, 0xFF, 0, 0, 0, 0, nullptr,         nullptr, 0, 0x00 }, // [08] action 3B70
};

// ===========================================================================
// TSSM PROFILES (3 variants from EN_DIAG.lib "C-TURN SIGNAL MODUL", group FF).
// The 42 part numbers collapse to 3 act/special-function combinations:
//   A  68920-01 : 4 actuators (646224) + 6 special functions  (68920/68921 -01 series)
//   B  68922-00 : 4 actuators (646224) + 9 special functions  (68922..69174 + DEFAULT)
//   C  68924-07 : 2 actuators (646260) + 9 special functions  (68924-07/68925-07/69976-08)
// The data stream (8F2DAC, 12 states) is identical across all 42, so it is NOT profiled.
// OBDSTAR shows the menu that matches the reported Parts Number (3C01/3C02), so selecting a
// profile sets that part number; the emulator's own UI mirrors the same act/spe set.
// All PIN and FOB operations live here as special functions, with FOB 1 and FOB 2 as
// SEPARATE entries (EN_DIAG 943344 layout), plus PIN read/change and PIN read.
// ===========================================================================
static const VpwActDef VPW_ACT_TSSM_2[] = {   // reduced actuator set (646260): turn-signal lamps only
  { "Lamp Turn Signal Left",  0x01, 2, 8, {0xAE,0x01,0x08,0x08,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x08,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Lamp Turn Signal Right", 0x02, 2, 8, {0xAE,0x01,0x10,0x10,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x10,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};

// EXACT OBDSTAR TSSM special-function menu (EN_DIAG SPEFUNC 943344, 9 entries). The 9-menu variants
// show all nine; the 6-menu variants show the first six (menu 01..06).
static const VpwSpeDef VPW_SPE_TSSM_9[] = {
  { "PIN read/change",                 0x01, 0x0017, 0, 0x3B, 0x41, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // editable PIN (3C41/3B41)
  { "Key FOB 1 assignment/replacement",0x02, 0x0016, 0, 0x3B, 0x70, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // editable FOB1 (3C70/71,3B70/71)
  { "Key FOB 2 assignment/replacement",0x03, 0x0016, 0, 0x3B, 0x72, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // editable FOB2 (3C72/73,3B72/73)
  // KNOWN LIMITATION (left as-is, not re-wired): EN_DIAG.lib 943344[04]/[05] actually drive pid
  // 0x41 - the SAME pid as the PIN - not pid 0x07: [04] "Disable" sends a bare 3B41 with no typed
  // input, [05] "Enable" requires the operator to type a 5-digit PIN (pre-filled from a 3C41 read)
  // which is then written via 3B41 ("Enable automatic vehicle arming after PIN typing" per OBDSTAR's
  // own description). That's a PIN-replay mechanism this catalog's plain kind=0 action model can't
  // represent, and guessing the exact "disable" sentinel value risks writing garbage into the real
  // anti-theft PIN on a real TSSM - left on the (also unverified, but at least non-PIN) pid 0x07
  // byte2 bits 0x02 pending confirmation of the real disable payload.
  { "Auto Arming Disable",             0x04, 0x0019, 0, 0x3B, 0x07, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // routine: clears byte2 bit0x02
  { "Auto Arming Enable",              0x05, 0x0019, 0, 0x3B, 0x07, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // routine: sets byte2 bit0x02
  // Sidecar/Service Mode: EN_DIAG.lib 943344[06]/[07] actually read/write pid 0x31/0x37 (their OWN
  // block, SpcPos=2 -> byte offset 0), NOT the 9432D4-family pid 0x07 block used elsewhere in this
  // file - corrected to match (previously both wrongly aliased pid 0x07, which would have hit the
  // Warn-Alarm/Storage/Auto-Arming/PIN-change block instead of these two toggles).
  { "Sidecar",                         0x06, 0x0019, 0, 0x3B, 0x31, 2,    2, 0, 0, 2, VPW_TSSM_YESNO, nullptr, 0, 0x01 }, // 3C31/3B31 byte0 bit0x01
  { "Service Mode",                    0x07, 0x0016, 0, 0x3B, 0x37, 2,    2, 0, 0, 2, VPW_TSSM_ONOFF, nullptr, 0, 0x01 }, // 3C37/3B37 byte0 bit0x01
  { "PIN read",                        0x08, 0x0016, 0, 0x3C, 0x41, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // read-only (3C41)
  { "Key FOB assignment",              0x09, 0x0016, 0, 0x3B, 0x70, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 }, // routine (3B70)
};
// 6-menu variants: the first six entries of 943344.
static const VpwSpeDef VPW_SPE_TSSM_6[] = {
  { "PIN read/change",                 0x01, 0x0017, 0, 0x3B, 0x41, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 },
  { "Key FOB 1 assignment/replacement",0x02, 0x0016, 0, 0x3B, 0x70, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 },
  { "Key FOB 2 assignment/replacement",0x03, 0x0016, 0, 0x3B, 0x72, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 },
  { "Auto Arming Disable",             0x04, 0x0019, 0, 0x3B, 0x07, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 },
  { "Auto Arming Enable",              0x05, 0x0019, 0, 0x3B, 0x07, 0xFF, 0, 0, 0, 0, nullptr,       nullptr, 0, 0x00 },
  { "Sidecar",                         0x06, 0x0019, 0, 0x3B, 0x31, 2,    2, 0, 0, 2, VPW_TSSM_YESNO, nullptr, 0, 0x01 }, // 3C31/3B31 byte0 bit0x01 (see VPW_SPE_TSSM_9's comment)
};

struct VpwTssmProfile {
  const char* name; const char* part_number;
  const VpwActDef* act; uint8_t act_count;
  const VpwSpeDef* spe; uint8_t spe_count;
};
static const VpwTssmProfile VPW_TSSM_PROFILES[] = {
  { "TSSM 68920-01 (4 act / 6 func)", "68920-01", VPW_ACT_TSSM,   4, VPW_SPE_TSSM_6, 6 },
  { "TSSM 68922-00 (4 act / 9 func)", "68922-00", VPW_ACT_TSSM,   4, VPW_SPE_TSSM_9, 9 },
  { "TSSM 68924-07 (2 act / 9 func)", "68924-07", VPW_ACT_TSSM_2, 2, VPW_SPE_TSSM_9, 9 },
};
static const uint8_t VPW_TSSM_PROFILE_COUNT = sizeof(VPW_TSSM_PROFILES)/sizeof(VPW_TSSM_PROFILES[0]);
static inline const VpwActDef* vpwTssmActFor(uint8_t prof, uint8_t& n){
  const VpwTssmProfile& P = VPW_TSSM_PROFILES[prof < VPW_TSSM_PROFILE_COUNT ? prof : 0]; n = P.act_count; return P.act;
}
static inline const VpwSpeDef* vpwTssmSpeFor(uint8_t prof, uint8_t& n){
  const VpwTssmProfile& P = VPW_TSSM_PROFILES[prof < VPW_TSSM_PROFILE_COUNT ? prof : 0]; n = P.spe_count; return P.spe;
}
