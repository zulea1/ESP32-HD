#pragma once
#include "vpw_catalog_types.h"

// Radio (0x0CF180) J1850 catalog.
static const VpwInfoItem VPW_INFO_RADIO[] = {
  { "Radio Part Number", 0x3C, 0x01, (uint8_t)'P' },
  { "Radio Part Number", 0x3C, 0x02, (uint8_t)'P' },
  { "Calibration ID", 0x3C, 0x13, (uint8_t)'C' },
  { "Calibration ID", 0x3C, 0x14, (uint8_t)'C' },
  // Intercom/Region/Speaker Config share their special function's pid (3B80/3B81) and are raw enum
  // bytes, not ASCII (OBDSTAR looks each one up in its own SpcChangeText list) - readInfoVpw cross-
  // references these three by exact name against VPW_SPE_RADIO's option lists (VPW_RAD_YESNO/
  // VPW_RAD_REGION/VPW_RAD_SPEAKER) the same way the live-data ENUM fix does, so they still carry
  // src='P' here (harmless fallback if no match is ever found) but are never actually shown as ASCII.
  { "Intercom", 0x3C, 0x81, (uint8_t)'P' },
  { "Radio Region Code", 0x3C, 0x80, (uint8_t)'P' },
  { "Speaker Configuration", 0x3C, 0x81, (uint8_t)'P' },
  // Live-data-style read (2A 01 10), not ASCII: EN_DIAG.lib ExpressTable 91A5DC000006 =
  // "int y;BYTE x1;y=x1*1.000000;" on command 2A0110, byte offset 1 - a plain 1-byte counter.
  { "Radio Trip Count", 0x2A, 0x10, (uint8_t)'N', 1.0f, 1 },
  { "Vehicle identification number (VIN)", 0x3C, 0x0F, (uint8_t)'V' },
  { "Vehicle identification number (VIN)", 0x3C, 0x10, (uint8_t)'V' },
  { "Vehicle identification number (VIN)", 0x3C, 0x11, (uint8_t)'V' },
};
// Option sets - EXACT OBDSTAR SpcChangeText lists from J1850-VPW radio profile 9437C0.
// Region byte values (OBDSTAR y = x1==0?0:x1+1 -> 0,2,3,4,5,6,7). Speaker writes the high-nibble
// value directly (0,0x10,0x40,0xB0,0x80); Intercom owns bit 0x01 of the same 3B81 byte.
static const VpwSpeOpt VPW_RAD_REGION[]  = {
  {"US Domestic",0}, {"Japan",2}, {"Australia",3}, {"HD International",4}, {"Brazil",5}, {"Russia",6}, {"New Zealand",7} };
static const VpwSpeOpt VPW_RAD_SPEAKER[] = {
  {"4 Spk + Special Audio, Amp - Enhanced EQ",0x00},
  {"2 Spk +/- Special Audio, Amp - Enhanced EQ",0x10},
  {"4 Spk +/- Special Audio, Amp - Standard EQ",0x40},
  {"2 Spk + Special Audio, Amp - Standard EQ",0xB0},
  {"4 Spk + Special Audio, Amp - Enhanced EQ (Tour-Pak/Saddle Bag)",0x80} };
static const VpwSpeOpt VPW_RAD_YESNO[]   = { {"No",0}, {"Yes",1} };
// Radio special functions - EXACT mirror of OBDSTAR J1850-VPW profile 9437C0.
//   name, menu, SpcMode, secure, cmd_mode, cmd_pid, spc_pos, kind, vmin, vmax, nopt, opts, unit, def
static const VpwSpeDef VPW_SPE_RADIO[] = {
  { "Radio Region Code",     0x01, 0x001A, 0, 0x3B, 0x80, 2,    2, 0, 0, 7, VPW_RAD_REGION,  nullptr, 0,    0x00 }, // [01] 3B80 byte0 enum - name matches VPW_INFO_RADIO's "Radio Region Code" exactly so readInfoVpw's option-text cross-reference (same trick as TSSM's live-data ENUM fix) finds it.
  { "Speaker Configuration", 0x02, 0x0028, 0, 0x3B, 0x81, 2,    2, 0, 0, 5, VPW_RAD_SPEAKER, nullptr, 0,    0xF0 }, // [02] 3B81 byte0 high nibble
  { "Intercom",              0x03, 0x0013, 0, 0x3B, 0x81, 2,    2, 0, 0, 2, VPW_RAD_YESNO,   nullptr, 0,    0x01 }, // [03] 3B81 byte0 bit0x01
  { "Radio pairing",         0x04, 0x001B, 0, 0x00, 0x00, 0xFF, 0, 0, 0, 0, nullptr,         nullptr, 0,    0x00 }, // [04] action
};
