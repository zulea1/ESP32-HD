// J1850-VPW module catalog HUB. Per-module arrays live in src/vpw/modules/<m>/vpw_<m>_catalog.h;
// this file wires them into the VPW_MODULES table + address lookups.
#pragma once
#include "vpw_catalog_types.h"
#include "ecm/vpw_ecm_catalog.h"
#include "ecm/vpw_ecm_profiles.h"      // 24 selectable A-EFI data-stream profiles
#include "abs/vpw_abs_catalog.h"
#include "tssm/vpw_tssm_catalog.h"
#include "speedo/vpw_speedo_catalog.h"
#include "radio/vpw_radio_catalog.h"

static const VpwModuleDef VPW_MODULES[] = {
  // ECM data stream is PROFILE-SELECTED (see vpwDsFor); the ds/count here is just profile 0 (default).
  { "ECM", EMU_ECM, 0x10, 0x0CF110, 0x0C10F1, VPW_ECM_PROFILES[0].ds, VPW_ECM_PROFILES[0].ds_count, VPW_INFO_ECM, 7, VPW_ACT_ECM, 5, VPW_SPE_ECM, 10, "INFO,DTC,ERASE,DS,ACT,SPEFUNC" },
  { "ABS", EMU_ABS, 0x28, 0x0CF128, 0x0C28F1, VPW_DS_ABS, 21, VPW_INFO_ABS, 4, VPW_ACT_ABS, 5, VPW_SPE_ABS, 0, "INFO,DTC,ERASE,DS,ACT,SPEFUNC" },
  { "TSSM", EMU_BCM, 0x40, 0x0CF140, 0x0C40F1, VPW_DS_TSSM, 12, VPW_INFO_TSSM, 6, VPW_ACT_TSSM, 4, VPW_SPE_TSSM, 8, "INFO,DTC,ERASE,DS,ACT,SPEFUNC" },
  { "SPEEDO", EMU_SPDO, 0x61, 0x0CF161, 0x0C61F1, nullptr, 0, VPW_INFO_SPEEDO, 5, VPW_ACT_SPEEDO, 3, VPW_SPE_SPEEDO, 1, "INFO,DTC,ERASE,ACT,SPEFUNC" },
  { "RADIO", EMU_RAD, 0x80, 0x0CF180, 0x0C80F1, nullptr, 0, VPW_INFO_RADIO, 11, nullptr, 0, VPW_SPE_RADIO, 4, "INFO,DTC,ERASE,SPEFUNC" },
  // HD VPW instrument clusters that are SEPARATE physical modules (own ECU addresses), auto-discovered
  // on the bus - mirrored 1:1 from the ESP32-HD-EMU emulator (MotoSys JDMoto): INS (0x60, Instrument
  // module) and SPDM (0x62, Speed module). Each has INFO + DTC/erase (19 02 / 19 10, erase 14) + 3
  // actuators, NO DS stream and NO special functions, matching the emulator's "INFO,DTC,ERASE,ACT"
  // menu. INS adds an Odometer(km) INFO item; both item[01] actuators use the emulator's own
  // calibration (Speedometer wire/2, Tachometer piecewise rpm) so tester and emulator agree.
  { "INS",  EMU_INS,  0x60, 0x0CF160, 0x0C60F1, nullptr, 0, VPW_INFO_INS,  3, VPW_ACT_INS,  3, nullptr, 0, "INFO,DTC,ERASE,ACT" },
  { "SPDM", EMU_SPDM, 0x62, 0x0CF162, 0x0C62F1, nullptr, 0, VPW_INFO_SPDM, 2, VPW_ACT_SPDM, 3, nullptr, 0, "INFO,DTC,ERASE,ACT" },
};
static const uint8_t VPW_MODULE_COUNT = sizeof(VPW_MODULES)/sizeof(VPW_MODULES[0]);

// Resolve a tester->ECU header (0x0C<addr>F1) or ECU addr to a VPW module index, or 0xFF.
static inline uint8_t vpwModuleByAddr(uint8_t ecu_addr){
  for(uint8_t i=0;i<VPW_MODULE_COUNT;i++) if(VPW_MODULES[i].ecu_addr==ecu_addr) return i;
  return 0xFF;
}
static inline int8_t vpwIndexForEmu(uint8_t emu_idx){
  for(uint8_t i=0;i<VPW_MODULE_COUNT;i++) if(VPW_MODULES[i].emu_idx==emu_idx) return (int8_t)i;
  return -1;
}

// Active data-stream for a module: the ECM uses the SELECTED A-EFI profile (prof index into
// VPW_ECM_PROFILES); every other module uses its single fixed catalog. Returns the item array and
// writes the count. This is the one accessor every DS consumer (serving, Web UI, seeding) must use.
static inline const VpwDsItem* vpwDsFor(uint8_t emu_idx, uint8_t prof, uint8_t& count){
  if(emu_idx==EMU_ECM){
    uint8_t p = (prof < VPW_ECM_PROFILE_COUNT) ? prof : 0;
    count = VPW_ECM_PROFILES[p].ds_count;
    return VPW_ECM_PROFILES[p].ds;
  }
  int8_t vi = vpwIndexForEmu(emu_idx);
  if(vi < 0){ count = 0; return nullptr; }
  count = VPW_MODULES[vi].ds_count;
  return VPW_MODULES[vi].ds;
}
static inline uint8_t vpwEcmProfileCount(){ return VPW_ECM_PROFILE_COUNT; }

// Active actuator / special-function set for a module. TSSM (BCM slot) is PROFILE-SELECTED
// (3 variants differ in actuator count + special-function count); every other module uses its
// single fixed catalog. These are the accessors every ACT/SPEFUNC consumer must use.
static inline const VpwActDef* vpwActFor(uint8_t emu_idx, uint8_t prof, uint8_t& count){
  if(emu_idx==EMU_BCM) return vpwTssmActFor(prof, count);
  if(emu_idx==EMU_ECM) return vpwEcmActFor(prof, count);   // 2 (Dyna) vs 5 (Touring/Softail)
  int8_t vi=vpwIndexForEmu(emu_idx); if(vi<0){ count=0; return nullptr; }
  count = VPW_MODULES[vi].act_count; return VPW_MODULES[vi].act;
}
static inline const VpwSpeDef* vpwSpeFor(uint8_t emu_idx, uint8_t prof, uint8_t& count){
  if(emu_idx==EMU_BCM) return vpwTssmSpeFor(prof, count);
  int8_t vi=vpwIndexForEmu(emu_idx); if(vi<0){ count=0; return nullptr; }
  count = VPW_MODULES[vi].spe_count; return VPW_MODULES[vi].spe;
}
static inline uint8_t vpwTssmProfileCnt(){ return VPW_TSSM_PROFILE_COUNT; }
// Profiles-per-module helper for the Web UI dropdown (ECM=13-style list, BCM=3, else 1).
static inline uint8_t vpwProfileCountFor(uint8_t emu_idx){
  if(emu_idx==EMU_ECM) return VPW_ECM_PROFILE_COUNT;
  if(emu_idx==EMU_BCM) return VPW_TSSM_PROFILE_COUNT;
  return 1;
}
