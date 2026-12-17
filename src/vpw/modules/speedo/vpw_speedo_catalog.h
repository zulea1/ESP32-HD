#pragma once
#include "vpw_catalog_types.h"

// Speedo (0x0CF161) J1850 catalog.
static const VpwInfoItem VPW_INFO_SPEEDO[] = {
  { "Parts Number", 0x3C, 0x01, (uint8_t)'P' },
  { "Parts Number", 0x3C, 0x02, (uint8_t)'P' },
  { "Calibration ID", 0x3C, 0x03, (uint8_t)'C' },
  { "Calibration ID", 0x3C, 0x04, (uint8_t)'C' },
  // OBDSTAR reads this through the live-data path (2A 01 2B), NOT an ASCII 3C block: EN_DIAG.lib
  // ExpressTable 8F31D4000003 = "int y;BYTE x1,x2,x3,x4;y=(x1*256*256*256+x2*256*256+x3*256+x4)*0.000400;"
  // - a 4-byte big-endian odometer tick count scaled to km (0.0004 km/tick = 0.4 m resolution).
  { "Odometer(km)", 0x2A, 0x2B, (uint8_t)'N', 0.0004f, 4 },
};
// INS - Instrument module (0x60, 0x0CF160). INFO mirrored from the ESP32-HD-EMU emulator's
// vpw_ins_catalog.h (itself extracted from MotoSys JDMoto_HARLEY.db JDMoto_INS): Part No (3C01),
// calibration ID (3C03), Odometer(km) (live 2A 01 25). The emulator serves ONLY these pids (not the
// 3C02/3C04 second halves the OBDSTAR real cluster uses), so the tester reads exactly this set to
// stay in lockstep with the emulator. Odometer per OBDSTAR H-INSTRUMENT (ExpressTable 8F3864000003):
// command 2A 01 25, 4 bytes big-endian x 0.25 km/tick (NOT 2A 01 2B / x0.0004 - that is the separate
// I-SPEEDO 0x61 odometer above; the two clusters use different PIDs and scales).
static const VpwInfoItem VPW_INFO_INS[] = {
  { "Part No",        0x3C, 0x01, (uint8_t)'P' },
  { "calibration ID", 0x3C, 0x03, (uint8_t)'C' },
  { "Odometer(km)",   0x2A, 0x25, (uint8_t)'N', 0.25f, 4 },
};
// SPDM - Speed module (0x62, 0x0CF162). INFO mirrored from the emulator's vpw_spdm_catalog.h
// (MotoSys JDMoto_TACHO): Part No (3C01) + calibration ID (3C03) only (no odometer item).
static const VpwInfoItem VPW_INFO_SPDM[] = {
  { "Part No",        0x3C, 0x01, (uint8_t)'P' },
  { "calibration ID", 0x3C, 0x03, (uint8_t)'C' },
};
// OBDSTAR speedometer ADJUST4 calibration (EN_DIAG.lib 646860F50000 [01]):
//   CmdValueChanged (wire) = 00,1C,38,54,70  ->  ValueChanged (display) = 0,56,112,169,225
static const VpwActCal VPW_SPEEDO_CAL[] = { {0,0}, {0x1C,56}, {0x38,112}, {0x54,169}, {0x70,225} };
static const VpwActDef VPW_ACT_SPEEDO[] = {
  { "Speedometer", 0x01, 4, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 0x03, 0, 225, 5, VPW_SPEEDO_CAL, "km/h" },
  { "All Warning Lights and Indicator Lights", 0x02, 2, 8, {0xAE,0x02,0x07,0x00,0xFF,0xFF,0xFF,0xFF}, 8, {0xAE,0x02,0x07,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "LCD display", 0x03, 2, 8, {0xAE,0xA0,0x80,0xFF,0xFF,0xFF,0xFF,0xFF}, 8, {0xAE,0xA0,0x80,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};
// --- INS (0x60) and SPDM (0x62) actuator sets, mirrored 1:1 from the ESP32-HD-EMU emulator
// (vpw_ins_catalog.h / vpw_spdm_catalog.h, extracted from MotoSys JDMoto). The three HD VPW
// instrument clusters are SEPARATE physical modules at their own addresses (I-SPEEDO 0x61, INS 0x60,
// SPDM 0x62), auto-discovered on the bus - not selectable profiles. All three share actuator items
// [02] All warning lights / [03] LCD; item [01] differs (Speedometer vs Tachometer). The calibration
// tables below are taken from the EMULATOR (so the tester's displayed value matches what the emulator
// decodes), which differs from the OBDSTAR speedo table used by the real 0x61 SPEEDO module.

// INS Speedometer (MotoSys 020006C01002): "0C 60 F1 AE 01 20 XX", display = wire/2 (y = x1/2),
// wire 0x00..0xFE -> gauge 0..127. Linear, two cal points plus origin.
static const VpwActCal VPW_INS_SPEEDO_CAL[] = { {0x00, 0}, {0x70, 56}, {0xFE, 127} };
static const VpwActDef VPW_ACT_INS[] = {   // INS (0x60) - Instrument module
  { "Speedometer", 0x01, 4, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 0x03, 0, 127, 3, VPW_INS_SPEEDO_CAL, "km/h" },
  { "All warning and indicator lights", 0x02, 2, 8, {0xAE,0x02,0x07,0x00,0xFF,0xFF,0xFF,0xFF}, 8, {0xAE,0x02,0x07,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Liquid crystal display", 0x03, 2, 8, {0xAE,0xA0,0x80,0xFF,0xFF,0xFF,0xFF,0xFF}, 8, {0xAE,0xA0,0x80,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};

// SPDM Tachometer (MotoSys 020008C01003): "0C 62 F1 AE 01 20 XX", value -> rpm, piecewise:
//   0x00->0, 0x10->1000, 0x1F->2000, 0x2F->3000, 0x3E->4000.
static const VpwActCal VPW_SPDM_TACHO_CAL[] = { {0x00,0}, {0x10,1000}, {0x1F,2000}, {0x2F,3000}, {0x3E,4000} };
static const VpwActDef VPW_ACT_SPDM[] = {   // SPDM (0x62) - Speed module
  { "Tachometer", 0x01, 4, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 8, {0xAE,0x01,0x20,0x00,0x00,0x00,0x00,0x00}, 0x03, 0, 4000, 5, VPW_SPDM_TACHO_CAL, "rpm" },
  { "All warning and indicator lights", 0x02, 2, 8, {0xAE,0x02,0x07,0x00,0xFF,0xFF,0xFF,0xFF}, 8, {0xAE,0x02,0x07,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
  { "Liquid crystal display", 0x03, 2, 8, {0xAE,0xA0,0x80,0xFF,0xFF,0xFF,0xFF,0xFF}, 8, {0xAE,0xA0,0x80,0x00,0x00,0x00,0x00,0x00}, 0xFF, 0, 0 },
};

// OBDSTAR J1850-VPW speedo profile 943C6C: option order is mile(0)/Km(1), written at SpcPos=2.
static const VpwSpeOpt VPW_SPEEDO_UNIT[] = { {"mile",0}, {"Km",1} };
//   name, menu, SpcMode, secure, cmd_mode, cmd_pid, spc_pos, kind, vmin, vmax, nopt, opts, unit, def
static const VpwSpeDef VPW_SPE_SPEEDO[] = {
  { "Odometer unit", 0x01, 0x0019, 0, 0x3B, 0x80, 2, 2, 0, 0, 2, VPW_SPEEDO_UNIT, nullptr, 0, 0x01 }, // [01] 3B80 byte0 bit0x01 (mile/Km)
};

