# ESP32-HD v22 build 02

Changes since the last release, **v12 build 13**.

## Upgrading from v12 build 13: full flash required

The partition table and the safe-boot firmware have changed (safe-boot 10.01 to 20.05, main app slot moved and enlarged), so an OTA update from v12 is **not** enough. Re-flash the whole chip once over USB:

```bash
pio run -e flash_full -t fullflash
```

This erases all saved settings (Wi-Fi, CAN bitrate, pin assignments). Later updates can again be done by OTA.

## New

- **J1850-VPW support** for pre-CAN Harley-Davidson models (ECM, ABS, TSSM, SPEEDO, RADIO): module scan, identification, DTC read/clear, live data, security access, actuator tests and special functions, including guided ABS bleed and TSSM key FOB assignment. Same screens as CAN, with an instant **CAN / VPW** toggle on the main screen. Default pins: TX GPIO 25, RX GPIO 27.
- **ECM map backup / restore over CAN**: S12X ECMs and older HCS12 ECMs (241/242). Backup to a 24 KB file; restore with checksum, ECM family and map version checks.
- **ECM map backup / restore over J1850-VPW** (ECM 0x10): backup to a 24 KB file; restore with header, checksum and ECU version checks, plus optional read-back verification.
- **Adapter mode** (OFF / ELM327 / GVRET / SLCAN, saved across reboots):
  - **ELM327 v1.5** over TCP port 35000 for Wi-Fi OBD apps, on CAN and J1850-VPW, including raw CAN mode and `ATMA` monitor.
  - **GVRET** bridge (TCP 23, auto-discovered by SavvyCAN) and **SLCAN** bridge (TCP 3333, python-can).
  - Optional 7DF..7FF CAN ID filter.
- Safe-boot page with device info, reboot and factory reset.
- Hardware schematics for CAN (TJA1051T3, TCAN332) and the J1850-VPW interface in `docs/HARDWARE.md`.

## Changed

- Source tree split into `src/can/`, `src/vpw/` and `src/common/`.
- Wi-Fi AP defaults: SSID `ESP32-HD-AP`, password `1122334455`.
- Web UI fits phone screens.
- README and screenshots updated.
