/**
 * ============================================================================
 * File      : src/vpw/handler/vpw_handler.h
 * Project   : ESP32 HD - UDS Diagnostic Service Tester (ISO 14229 / ISO 15765-2) + J1850-VPW
 * Copyright : (c) 2026 Henzulea Daniel email: <zulea1@gmail.com>
 * License   : GNU General Public License v3.0 or later (GPL-3.0-or-later) - see LICENSE
 * ============================================================================
 * VpwHandler is the J1850-VPW counterpart of the CAN/UDS side's UdsHandler (src/common/
 * uds_handler.*) - a completely separate transport/protocol talking to a completely different,
 * older generation of Harley-Davidson module (EFI/ECM, ABS, TSSM, Speedo, Radio). Its public
 * methods are deliberately named/shaped to mirror UdsHandler's operation surface 1:1 (scan,
 * identify, DTC read/clear, live data, actuator control, special-function read/write, security
 * unlock, raw transaction) so that web_server.cpp can dispatch the SAME endpoints to either
 * handler based on TesterSettings::active_bus, instead of carrying a separate VPW URL space.
 *
 * A VPW module is addressed by its 1-byte J1850 address (0x10 ECM, 0x28 ABS, 0x40 TSSM, 0x61
 * SPEEDO, 0x80 RADIO - see src/vpw/modules/vpw_model.h) - NOT a CAN 11-bit ID. Every method here
 * takes that address directly (the same way UdsHandler takes a CAN id), so web_server.cpp's
 * existing `id=0x..` query-string convention is reused unchanged for both buses.
 *
 * Nothing here is shared with, included by, or includes anything from src/can/ or
 * src/common/uds_handler.*; the only project-wide files this handler and the CAN/UDS side both
 * include are src/common/config.h (GPIO pin + settings definitions) and standard Arduino headers.
 *
 * PROTOCOL (reverse-engineered from the OBDSTAR EN_DIAG.lib via the ESP32-HD-EMU bike-simulator
 * project - see src/vpw/modules/vpw_catalog_types.h for the full per-module catalog this handler
 * walks):
 *   tester -> ECU : 0C <ecu_addr> F1 | <mode> <data...> | CRC8(poly 0x1D)   (VpwPhy appends the CRC)
 *   ECU -> tester : 0C F1 <ecu_addr> | <mode|0x40> <data...> | CRC8
 *   0x20            start-comms / init          -> 0x60
 *   0x10 / 0x3E     session / tester-present     -> 0x50 / 0x7E
 *   0x3C <pid>      read ID/config block by PID  -> 0x7C <pid> <data>   (pid echoed)
 *   0x3B <pid> ...  write config block / value   -> 0x7B <pid>
 *   0x2A 01 <pid>   read live-data stream by PID -> 0x6A 01 <data(6)>   (pid NOT echoed)
 *   0x27 01|02      SecurityAccess seed / key    -> 0x67 01 seedHi seedLo | 0x67 02 <status>
 *   0x19 <sub>      read DTCs                    -> 0x59 <sub> (b0 b1)*n
 *   0x14            clear DTCs                   -> 0x54
 *   0xAE ...        actuator control             -> 0xEE ...
 * ============================================================================
 */
#pragma once
#include <Arduino.h>
#include "vpw_catalog_types.h"

// One decoded live-data-stream or info item, ready to hand to the Web UI as JSON.
struct VpwLiveValue {
    const char* name;
    const char* unit;
    float       value;     // NUM/U16: engineering value. FLAG: 0.0/1.0. ENUM: raw index.
    bool        ok;        // false = request timed out / errored (value is 0)
    uint8_t     kind;      // VpwValKind (VPW_NUM/VPW_U16/VPW_FLAG/VPW_ENUM) - so the Web UI can show
                            // a FLAG as "Yes"/"No" instead of a brute "1.00", same convention as a
                            // special function's own option dropdown - not just a formatted number.
    const VpwSpeOpt* enumOpts;   // ENUM only: the matching special function's option-text list, if
    uint8_t          enumOptN;   // this module/profile has a special function of the same name (e.g.
                                  // TSSM's "Warn Alarm Sensitiv" live item mirrors its special-
                                  // function config value) - 0 when none matches, nullptr/0 otherwise.
};

struct VpwInfoValue {
    const char* name;
    char        text[32];  // ASCII identity string (VIN/part/serial/calibration), or hex if non-ASCII
    bool        ok;
};

// Outcome of a 0x27 SecurityAccess seed/key exchange.
struct VpwSecResult {
    bool     seedOk;
    uint16_t seed;
    bool     keyExchanged;
    bool     accepted;      // true = ECU replied VPW_KEY_ACCEPT (0x34) or a plain positive ack
    uint8_t  table;         // which seed->key table was used (module-specific; 0 = n/a)
};

// What a module supports, so the UI can show/hide the same dashboard buttons it does for CAN
// modules that lack a given operation (e.g. CAN's LHC has no DTC table, RAD has no live data).
struct VpwModuleCaps { bool dtc; bool inputs; bool outputs; bool special; };

class VpwHandler {
public:
    // Bring up the VPW PHY on the given GPIOs. Mirrors CanDriver::init() - called unconditionally
    // at boot (see main.cpp) so switching TesterSettings::active_bus at runtime needs no re-init.
    static bool begin(uint8_t txPin, uint8_t rxPin);
    static void end();
    static bool isReady();

    // Module catalog accessors (thin wrappers over VPW_MODULES / vpw_model.h).
    static uint8_t  moduleCount();                          // catalog size (5)
    static const VpwModuleDef& moduleDefByIndex(uint8_t idx);
    static int8_t   moduleIndexForAddr(uint8_t addr);        // -1 if addr is not a known VPW module
    static bool      moduleCapsForAddr(uint8_t addr, VpwModuleCaps& caps);

    // Mirrors UdsHandler::searchModulesSynchronous(ids,max,&n,timeout) - probes every cataloged
    // VPW address with a 0x20 start-comms and collects the ones that answer -> Module scan.
    static bool searchModulesVpw(uint8_t* foundAddrs, uint8_t maxCount, uint8_t& foundCount, uint32_t timeoutMs = 120);

    // Mode 0x20 start-comms handshake to one module (also what searchModulesVpw probes with).
    static bool vpwInit(uint8_t addr, uint32_t timeoutMs = 120);

    // Session keep-alive (OBDSTAR LINKCMD=3C01 @ KEEPTIME=1000). Call periodically from the main
    // loop while a VPW module session is open; internally rate-limited to one 3C01 per ~1 s of bus
    // idle, so it holds the module's session open between operations without ever colliding with one.
    static void sessionKeepAlive(uint8_t addr);

    // Read the vehicle VIN from the EFI/ECM (0x10) - the module that always holds it on VPW. Lets the
    // Vehicle block be shown on modules that carry no VIN field of their own (ABS/TSSM/SPEEDO/INS/
    // SPDM). Returns true and fills `out` (needs >= 18 bytes) with the 17-char VIN on success.
    static bool readGlobalVin(char* out, size_t outLen);

    // Mirrors readFamilyId/readDidSynchronous -> ECU identification (VIN/part/serial/calibration
    // ASCII fields, mode 0x3C per module.info[]). Returns the number of items written (<= maxItems).
    static uint8_t readInfoVpw(uint8_t addr, VpwInfoValue* out, uint8_t maxItems);

    // Mirrors readDtcSynchronous/clearDtcSynchronous (mode 0x19/0x14). Each code is the raw 2-byte
    // (b0,b1) pair the ECU returns - there is no authoritative J1850 DTC description table (the CAN
    // side's hd_dtc_db.h does not apply here), so the Web UI shows them as raw hex.
    static int16_t readDtcVpw(uint8_t addr, uint8_t out[][2], uint8_t maxCodes);
    static bool    clearDtcVpw(uint8_t addr);

    // Catalog listing accessors for the Web UI (build the actuator/special-function button list and
    // the profile dropdown before the user picks one to run) - thin pass-throughs to vpwActFor/
    // vpwSpeFor/vpwProfileCountFor (vpw_model.h), which also resolve ECM/TSSM's profile-selected sets.
    static uint8_t  profileCountForAddr(uint8_t addr);

    // Auto-detects which catalog profile actually matches the real ECU on this address, exactly
    // like the OBDSTAR tester this project reverse-engineers: ECM sends 3C06 and hex-matches the
    // reply against each profile's 4-byte signature (CSysAnalyze::GetSystemCode002); TSSM reads its
    // Parts Number (3C01+3C02) and matches it against each profile's part number. Every other
    // module has exactly one profile and always returns 0. Detected once per address and cached;
    // the cache is cleared on every searchModulesVpw() scan so reconnecting to a different bike
    // re-detects. This is what every profile-dependent method below should be driven by - the web
    // UI's own profile selection, if any, is not consulted.
    static uint8_t  activeProfileForAddr(uint8_t addr);

    static uint8_t  actuatorCount(uint8_t addr, uint8_t profile);
    static const VpwActDef* actuatorDef(uint8_t addr, uint8_t profile, uint8_t idx); // nullptr if OOB
    static uint8_t  specialCount(uint8_t addr, uint8_t profile);
    static const VpwSpeDef* specialDef(uint8_t addr, uint8_t profile, uint8_t idx);  // nullptr if OOB

    // Mirrors the readXInputs0200Synchronous + parse*0200 pair -> Live data stream. Walks the
    // module's (profile-selected, for ECM/TSSM) VpwDsItem[] with 0x2A 01 <pid> reads, decoded per
    // item. Returns the number of items written (<= maxItems).
    static uint8_t readLiveVpw(uint8_t addr, uint8_t profile, VpwLiveValue* out, uint8_t maxItems);

    // Mirrors SecurityAccess (0x27 01 seed / 0x27 02 key) using this module's known seed->key table
    // (ABS, ECM/EFI, TSSM; any other module gets a best-effort zero key, matching what a real
    // OBDSTAR would send for an unrecognized unit).
    static VpwSecResult unlockVpw(uint8_t addr);

    // Mirrors controlActuatorOutput/controlAbsActuatorOutput -> Actuator tests. Sends the catalog's
    // on[]/off[] byte sequence (mode 0xAE) verbatim; for an ADJUST/ADJUST4 item, `value` overwrites
    // the wire byte at VpwActDef::var_pos.
    static bool controlActuatorVpw(uint8_t addr, uint8_t profile, uint8_t actIdx, bool turnOn, int16_t value = 0);
    // Read back the current value of an ADJUST actuator (e.g. ECM Idle speed control -> live rpm).
    static bool readActuatorValueVpw(uint8_t addr, uint8_t profile, uint8_t actIdx, int16_t& value);

    // Mirrors WriteDID (0x2E)/ReadDID (0x22) for special functions -> Special functions read/write
    // (mode 0x3C/0x3B). Handles the catalog's shared-block read-modify-write-with-wmask pattern.
    static bool readSpecialVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, int16_t& outValue);
    static bool writeSpecialVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, int16_t value);

    // A handful of special functions carry a value too wide for the generic int16 read/write above:
    // the Anti-theft PIN (TSSM cmd_pid 0x41, 5 decimal digits) and a Key FOB serial (cmd_pid 0x70/
    // 0x72, a 12-byte serial read/written as two 6-byte halves, pid and pid+1) - mirrors the CAN
    // side's dedicated BCM PIN/FOB handling. outText/text is a short ASCII form: "01234" for a PIN,
    // 24 upper-case hex chars (no separators) for a FOB serial. Identifies which of the two by the
    // matched VpwSpeDef's own cmd_pid, so it works for any profile's PIN/FOB entry.
    static bool readSpecialTextVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, char* outText, size_t outLen);
    static bool writeSpecialTextVpw(uint8_t addr, uint8_t profile, uint8_t speIdx, const char* text);

    // Mirrors UdsHandler::rawTransaction(id,req,len,&res,timeout) - manual request console.
    // Single exchange with an explicit header/priority byte and retry count (guided procedures).
    static bool rawFrameVpw(uint8_t priority, uint8_t addr, uint8_t mode, const uint8_t* payload, uint8_t payloadLen,
                            uint8_t* respBuf, uint8_t respBufMax, uint8_t& respLen, uint32_t timeoutMs = 150, uint8_t retries = 1);
    static bool rawTransactionVpw(uint8_t addr, uint8_t mode, const uint8_t* payload, uint8_t payloadLen,
                                   uint8_t* respBuf, uint8_t respBufMax, uint8_t& respLen, uint32_t timeoutMs = 150);

    // Generic J1850 exchange for the ELM327 TCP server (src/common/elm_server.cpp): sends `frame`
    // verbatim (3 header bytes + data; the PHY appends the CRC) under the same VPW bus mutex as every
    // other VPW operation, then hands EVERY received frame (header + data, CRC stripped) to sink()
    // until `respTimeoutMs` passes without sink() accepting one (the window restarts after each
    // accepted frame, like ELM327's ATST) - hard-capped at 3 s. Unlike rawFrameVpw() it does not
    // assume physical addressing, so functional requests (68 6A F1 ...) with several responders work.
    // Returns the number of frames sink() accepted, -1 if the bus mutex was not free within
    // lockTimeoutMs, -2 if the PHY is not ready / the frame is invalid / the transmit failed.
    typedef bool (*FrameSink)(const uint8_t* frame, uint8_t len, void* ctx);
    static int rawFramesVpw(const uint8_t* frame, uint8_t len, uint32_t lockTimeoutMs, uint32_t respTimeoutMs,
                            FrameSink sink, void* ctx);

    // Exclusive use of the VPW bus for a long job (ECM map backup/restore, vpw_ecm_map.cpp). While a task holds it,
    // every other VPW exchange (HTTP requests, the session keep-alive, the ELM327 server) fails at once instead of
    // waiting for the whole job, so the single web task never stalls on the bus mutex.
    static bool busLock(uint32_t timeoutMs);
    static void busUnlock();
    static bool busReserved();

    // Counters for the Web UI / diagnostics (delegates to VpwPhy) - the VPW analogue of CAN's
    // activity/bus-off indicators.
    static uint32_t txFrames();
    static uint32_t rxFrames();
    static uint32_t rxCrcErrors();
};
