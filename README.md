# ESP32-HD

**Open-source diagnostic tester for Harley-Davidson motorcycles, on an ESP32 with a browser UI.**

ESP32-HD connects to the bike's diagnostic connector and serves its own web interface over Wi-Fi. Open it from any phone or laptop browser: no app, no dongle subscription, no internet needed at the bike.

It talks to both Harley-Davidson diagnostic buses:

- **CAN** (500 kbps, UDS over ISO-TP) on newer bikes: ECM, ABS, BCM, SCM, SPDO, RAD, LHC, RHC, EHCU.
- **J1850-VPW** on older, pre-CAN bikes: ECM, ABS, TSSM, SPEEDO, RADIO.

> ⚠️ ESP32-HD talks to live control modules and can drive real actuators (ABS pump and valves, relays, fuel pump) and rewrite ECM calibrations. Read [Safety](#safety) before connecting it to a bike.

![Module list](docs/screenshots/01-module-list.png)

## Features

| Function | What it does |
|---|---|
| **Module scan** | Finds the modules on the bus and shows the number of stored trouble codes for each one. *Display All* lists every known address. |
| **ECU identification** | Part number, calibration ID, software/hardware version, serial number, and the vehicle decoded from the VIN (model, engine, year). |
| **Trouble codes** | Read and clear DTCs per module, or scan all modules at once. Built-in offline database of 1,685 code descriptions. |
| **Live data** | Live module inputs: sensors, switches and states (41 parameters on the ECM). |
| **Output tests** | Switch actuators on and off from the browser: fuel pump, fans, relays, lamps, exhaust flap, throttle sweep, idle speed. |
| **Special functions** | Per-module service routines: idle speed, TPS reset, clearing adaptations, speedometer calibration, TPMS, VIN write, configuration options. |
| **Security** | Read/write the anti-theft PIN and assign key fobs (1 or 2), with the module's seed/key security access. |
| **Guided ABS bleed** | Step-by-step front and rear brake bleed, with live pump/valve commands and brake-pressure feedback. |
| **ECM map backup / restore** | Save the ECM calibration to a file and write it back, on CAN and on J1850. Files are checked (header, checksum, ECM version) before anything is written. |
| **Adapter mode** | Turns the device into a Wi-Fi CAN adapter for PC and phone tools: **ELM327** (TCP 35000, CAN and J1850), **GVRET** (TCP 23, SavvyCAN) or **SLCAN** (TCP 3333, python-can). |
| **OTA updates** | Update the firmware from the browser. A separate recovery firmware keeps the device usable if an update fails. |

On J1850 bikes the same screens are used: module scan, identification, trouble codes, live data, output tests and special functions. The **CAN / VPW** switch on the main screen selects the bus, with no reboot.

## Screenshots

| | | |
|---|---|---|
| ![Module dashboard](docs/screenshots/02-module-dashboard.png) Module functions | ![ECU identification](docs/screenshots/03-ecu-identification.png) ECU identification | ![Trouble codes](docs/screenshots/04-dtc-read-clear.png) Trouble codes |
| ![Live data](docs/screenshots/05-live-data.png) Live data | ![Output tests](docs/screenshots/06-output-tests.png) Output tests | ![Special functions](docs/screenshots/07-special-functions.png) ECM special functions |
| ![PIN and key fobs](docs/screenshots/08-bcm-pin-and-fob.png) PIN and key fobs | ![ABS bleed](docs/screenshots/09-abs-bleed.png) Guided ABS bleed | ![J1850 modules](docs/screenshots/10-j1850-modules.png) J1850-VPW modules |
| ![Adapter mode](docs/screenshots/11-adapter-mode.png) Adapter mode (ELM327) | ![Settings](docs/screenshots/12-settings.png) Settings | ![System status](docs/screenshots/13-system-status.png) System status |

## Hardware

- Any **ESP32** dev board with 4 MB flash.
- **CAN bikes:** a 3.3 V CAN transceiver such as **TCAN332** or **TJA1051T/3** (TJA1043 also supported), at the bike's 6-pin diagnostic connector.
- **J1850 bikes:** a small interface with three BC548 transistors, at the 4-pin diagnostic connector.
- Powered from the bike: 12 V → 5 V DC/DC module into the board's 5V/VIN.

| Signal | ESP32 pin (default) |
|---|---|
| CAN TX / RX | GPIO 22 / GPIO 21 |
| J1850 TX / RX | GPIO 25 / GPIO 27 |
| Bus activity LED | GPIO 2 |
| Status LED | GPIO 15 |
| Recovery button (to GND) | GPIO 4 |

Schematics, connector pinouts and parts lists: **[docs/HARDWARE.md](docs/HARDWARE.md)**.

## Getting started

### Build and flash

Built with [PlatformIO](https://platformio.org/).

```bash
git clone https://github.com/zulea1/ESP32-HD.git
cd ESP32-HD
pio run -e flash_full -t fullflash     # first flash of a new chip: erases it, writes the app and the recovery firmware
pio run -e esp32_hd -t upload          # later updates over USB, keeps the settings
```

Add `--upload-port COM5` (Windows) or `--upload-port /dev/ttyUSB0` (Linux/macOS) if the port is not found. After the first flash, updates can also be done from the browser (upload icon in the header).

### Use

1. Power the board. It starts the Wi-Fi access point **`ESP32-HD-AP`** (password `1122334455`).
2. Connect a phone or laptop to it and open **http://192.168.4.1**.
3. Choose **CAN** or **VPW**, tap **Search**, pick a module.

For adapter mode, choose **ELM327**, **GVRET** or **SLCAN** in the **Adapter** drop-down and point the PC or phone tool at `192.168.4.1` on the port shown on screen. Set the drop-down back to **OFF** to return to the diagnostic screens.

### Settings

The gear icon opens the settings: device name, Wi-Fi mode (own access point, or joining your Wi-Fi network), CAN bit rate, transceiver type and all bus pins. The chip icon shows the system status (network, memory, flash, bus counters).

## Status

- **CAN diagnostics** work on real hardware.
- **J1850-VPW** is complete in the firmware but not yet tested on a real J1850 bike.
- **ECM map backup / restore** is tested against simulated ECMs (CAN also against reference bus logs), not yet on a real ECM.
- J1850 trouble codes are shown as raw codes (no J1850 description database yet).

Reports from real bikes are very welcome.

## Safety

This tool can run ABS pumps and valves, relays and the fuel pump, write security data (PIN, key fobs) and erase and rewrite the ECM calibration. Use it with the bike on a stand, ignition on, engine off unless a test says otherwise, and a battery charger connected for map writes. Always keep a map backup before a restore: a restore that stops in the middle leaves the ECM without a valid map until it is repeated. The guided procedures have built-in checks, but they do not replace the on-screen instructions or normal workshop safety.

## License

GPL-3.0-or-later. See [`LICENSE`](LICENSE). Copyright © 2026 Henzulea Daniel email: zulea1@gmail.com
