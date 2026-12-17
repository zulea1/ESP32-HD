/**
 * ============================================================================
 * File      : src/vpw/modules/vpw_catalog_types.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2) + J1850-VPW
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * ============================================================================
 * Harley-Davidson J1850-VPW (Delphi) module + parameter catalog data types, ported from the
 * ESP32-HD-EMU bike simulator project's reverse-engineered catalog (itself extracted from the
 * OBDSTAR EN_DIAG.lib). Drives the tester-side VPW message builder (src/vpw/driver/vpw_driver.cpp)
 * and the VPW Web UI panel. Fully independent of the CAN/UDS (ISO 14229) side of this project -
 * nothing in src/vpw/ is included by, or includes, anything in src/can/.
 *
 * J1850 message model (per module):
 *   tester -> ECU : 0C <ecu_addr> F1 | <mode> <data...> | CRC8(poly 0x1D)
 *   ECU -> tester : 0C F1 <ecu_addr> | <mode|0x40> <data...> | CRC8
 *   mode 0x3C = read ID/config by PID (ASCII/raw)   -> resp 0x7C
 *   mode 0x2A = read live data by PID (0x2A 01 <pid>)-> resp 0x6A
 *   mode 0x20 = init/start-comms (OBDSTAR INITCMD=0C10F120BA, where BA is the frame
 *               CRC-8, NOT a data byte - the payload is empty) -> resp 0x60 (+CRC)
 */
#pragma once
#include <Arduino.h>

// Module-type tag used by VpwModuleDef.emu_idx (and the vpwDsFor/vpwActFor/vpwSpeFor dispatchers
// below) to pick the right catalog/profile set. Named EMU_* to match the field names the catalog
// data tables (ported from the ESP32-HD-EMU project) already use - nothing to do with the CAN
// side's own module enum, and not shared with it.
enum VpwEmuIdx : uint8_t { EMU_ECM = 0, EMU_ABS = 1, EMU_BCM = 2, EMU_SPDO = 3, EMU_RAD = 4,
                           EMU_INS = 5, EMU_SPDM = 6 };

#define VPW_MODE_INIT     0x20
#define VPW_MODE_READID   0x3C
#define VPW_MODE_READLIVE 0x2A
#define VPW_RESP_FLAG     0x40   // positive response = request mode | 0x40

enum VpwValKind : uint8_t { VPW_NUM=0, VPW_U16=1, VPW_FLAG=2, VPW_ENUM=3 };

struct VpwDsItem {
  const char* name;
  const char* unit;
  uint8_t  mode;    // VPW_MODE_READLIVE (0x2A) or VPW_MODE_READID (0x3C)
  uint8_t  pid;     // PID byte
  uint8_t  kind;    // VpwValKind
  uint8_t  pos0;    // byte position in the response data block
  uint8_t  pos1;    // 2nd byte for U16, else 0xFF
  uint8_t  mask;    // bit mask for VPW_FLAG
  float    scale;   // engineering = raw*scale + offset
  float    offset;
};
// src: V P S C (VIN/Part/Serial/Calib) = ASCII text field, read via mode 0x3C exactly like the
// identity fields. 'N' = numeric: the OBDSTAR source decodes this one through a live-data-style
// mode 0x2A read (payload 0x01+pid, same as a DS item) and a scale factor instead of ASCII text -
// e.g. Speedo's Odometer(km) (4-byte big-endian * 0.0004) and Radio's Trip Count (1 byte * 1).
// scale/nbytes are only meaningful when src=='N'; every existing ASCII entry leaves them at their
// aggregate-init default of 0, which readInfoVpw treats as "not numeric".
struct VpwInfoItem { const char* name; uint8_t mode; uint8_t pid; uint8_t src; float scale; uint8_t nbytes; };

// Actuator (J1850 mode 0xAE) definition. The emulator matches an inbound AE command
// against on[]/off[] (ADJUST items match the fixed bytes and read the value at var_pos)
// to know which named actuator the tester drove and its state.
enum VpwActKind : uint8_t { VACT_PULSE=1, VACT_ONOFF=2, VACT_ADJUST4=4, VACT_ADJUST=5 };
// ADJUST4 wire<->display calibration point. OBDSTAR stores the value the user sees (ValueChanged)
// separately from the byte it puts on the wire (CmdValueChanged); e.g. Speedometer wire 0x38 (56)
// is displayed as 112. Each point pairs a wire byte with the display value OBDSTAR shows for it;
// the emulator interpolates piecewise-linearly so the Web UI mirrors the tester's number exactly.
struct VpwActCal { int16_t wire; int16_t disp; };
struct VpwActDef {
  const char* name; uint8_t menuid; uint8_t kind;
  uint8_t onlen;  uint8_t on[8];
  uint8_t offlen; uint8_t off[8];
  uint8_t var_pos;               // ADJUST: index of the value byte in the command (0xFF = none)
  int16_t vmin, vmax;
  uint8_t ncal; const VpwActCal* cal;  // ADJUST4 wire<->display map; 0/nullptr = identity (value == wire byte)
  const char* unit;              // display unit for ADJUST items (e.g. "rpm", "km/h"); nullptr = none
};
// Convert a raw wire byte read at var_pos to the value OBDSTAR displays (ValueChanged domain).
// With no calibration the wire byte is shown as-is.
static inline int16_t vpwActWireToDisp(const VpwActDef& A, int16_t wire) {
  if (!A.ncal || !A.cal) return wire;
  const VpwActCal* c = A.cal; uint8_t n = A.ncal;
  if (wire <= c[0].wire) return c[0].disp;
  for (uint8_t i = 1; i < n; i++) {
    if (wire <= c[i].wire) {
      int32_t w0 = c[i-1].wire, w1 = c[i].wire, d0 = c[i-1].disp, d1 = c[i].disp;
      if (w1 == w0) return (int16_t)d1;
      return (int16_t)(d0 + (int32_t)(wire - w0) * (d1 - d0) / (w1 - w0));
    }
  }
  return c[n-1].disp;
}
// Inverse of vpwActWireToDisp: convert the value the Web UI shows/accepts (OBDSTAR's ValueChanged
// domain, e.g. km/h or rpm) back to the raw wire byte an ADJUST/ADJUST4 actuator write needs at
// var_pos (OBDSTAR's CmdValueChanged domain). Piecewise-linear inverse of the same cal table, so a
// write round-trips exactly through the same points a read would decode. With no calibration the
// display value IS the wire byte (identity), same convention as vpwActWireToDisp.
static inline int16_t vpwActDispToWire(const VpwActDef& A, int16_t disp) {
  if (!A.ncal || !A.cal) return disp;
  const VpwActCal* c = A.cal; uint8_t n = A.ncal;
  if (disp <= c[0].disp) return c[0].wire;
  for (uint8_t i = 1; i < n; i++) {
    if (disp <= c[i].disp) {
      int32_t w0 = c[i-1].wire, w1 = c[i].wire, d0 = c[i-1].disp, d1 = c[i].disp;
      if (d1 == d0) return (int16_t)w1;
      return (int16_t)(w0 + (int32_t)(disp - d0) * (w1 - w0) / (d1 - d0));
    }
  }
  return c[n-1].wire;
}
// One selectable option for an option-type (kind 2) special function.
struct VpwSpeOpt { const char* text; int16_t val; };

// Special-function definition (J1850 3B write / 3C read, optional security 0x27).
// Enriched (like the CAN CanSpeDef) so the Web UI shows proper fields/dropdowns and a seeded
// initial value - not a bare "0" box.
struct VpwSpeDef {
  const char* name; uint8_t menuid; uint16_t mode; uint8_t secure;
  uint8_t cmd_mode; uint8_t cmd_pid;
  // For a 3B<pid> read-modify-write block special function (OBDSTAR SpcReadCmd/SpcWriteCmd),
  // spc_pos is OBDSTAR's SpcPos EXACTLY as in EN_DIAG.lib. NOTE: OBDSTAR's SpcPos counts the 2-byte
  // 3C/3B reply header (mode+pid) - so the actual byte index inside the stored PID block is
  // (spc_pos - 2). Always convert with vpwBlockIndex() before indexing a block.
  // 0xFF = the value is written/stored directly (not a byte inside a shared block).
  uint8_t spc_pos;
  // UI/semantics: kind 0=action(invoke, no value), 1=numeric adjust, 2=option(select).
  uint8_t kind;
  int16_t vmin, vmax;               // numeric range (kind 1)
  uint8_t nopt; const VpwSpeOpt* opts;   // options (kind 2)
  const char* unit;                 // numeric unit (e.g. "rpm")
  int16_t def;                      // seeded initial value (raw byte / rpm / option value / masked bits)
  // Bit mask this item owns inside its shared block byte (from OBDSTAR SPCWriteValueExpress). 0 = the
  // item owns the whole byte (direct enum/value). Non-zero = a bit toggle: current = (byte & wmask),
  // write = (byte & ~wmask) | value. Lets several toggles share one byte independently (e.g. EFI
  // Cruise 0x04 and Side Stand 0x01 both at byte 4), exactly as the ECU stores them.
  uint8_t wmask;
};

// OBDSTAR SpcPos -> byte index inside the stored PID block (it counts the 2-byte 3C/3B header).
static inline uint8_t vpwBlockIndex(uint8_t spc_pos) { return (spc_pos >= 2) ? (uint8_t)(spc_pos - 2) : 0; }

struct VpwModuleDef {
  const char* key;
  uint8_t  emu_idx;
  uint8_t  ecu_addr;      // low byte of 0x0CF1xx
  uint32_t ecuid;         // ECU source address word (0x0CF1xx)
  uint32_t head;          // tester->ECU header (0x0C<addr>F1)
  const VpwDsItem*  ds;   uint8_t ds_count;
  const VpwInfoItem* info; uint8_t info_count;
  const VpwActDef*  act;  uint8_t act_count;
  const VpwSpeDef*  spe;  uint8_t spe_count;
  const char* menu;
};

