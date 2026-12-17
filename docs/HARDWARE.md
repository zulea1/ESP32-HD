# ESP32-HD hardware

ESP32-HD runs on any ESP32 dev board (4 MB flash). What you add next to the board depends on the bus your
motorcycle has:

| Bike | Bus | Interface | Diagnostic connector |
|---|---|---|---|
| Newer, CAN-based Harley-Davidson | HS-CAN 500 kbps (UDS) | CAN transceiver: **TCAN332** or **TJA1051T/3** (or TJA1043, see below) | 6-pin |
| Older, pre-CAN Harley-Davidson | SAE J1850-VPW | Small discrete **transistor interface** (below) | 4-pin |

The firmware brings up both buses at boot. You choose which one the UI talks to with the **CAN / VPW**
toggle on the main screen, so one board can carry both interfaces.

All three variants below share the same power supply and the same two LEDs.

## Common parts

**Power.** The board is powered from the bike: +12 V from the diagnostic connector goes into a small
**12 V → 5 V DC/DC** module whose output feeds the ESP32 board's **5V / VIN** pin. The board's own regulator
makes 3.3 V from it. All grounds (connector GND, DC/DC, ESP32, transceiver) are tied together.

**LEDs.** Two LEDs, each with a **330 Ω** resistor from the GPIO to the LED anode and the cathode to GND:

| LED | GPIO (fixed) | Meaning |
|---|---|---|
| Bus / CAN activity | **GPIO 2** | blinks on CAN bus traffic (the J1850 side does not drive it) |
| System status | **GPIO 15** | blinks while idle, stays on during an active CAN diagnostic session |

**Safe-boot button.** Optional push button from **GPIO 4** to GND (fixed pin). Held at power-up, or held for
more than 3 s while running, it starts the recovery (safe-boot) firmware.

The CAN and VPW pin numbers on this page are firmware **defaults**: they can be changed in **Settings** (stored in
NVS) and come back after a full settings reset. The two LED pins and the safe-boot pin are fixed.

![Settings: CAN transceiver type and pins](screenshots/12-settings.png)

---

## Variant 1: J1850-VPW interface with transistors (pre-CAN bikes)

![ESP32 J1850 VPW interface](hardware/esp32-j1850-vpw-interface.png)

A discrete line driver and receiver for the single-wire J1850-VPW bus, built from three BC548 transistors.

| Signal | ESP32 pin (default) |
|---|---|
| VPW TX → interface | **GPIO 25** |
| VPW RX ← interface | **GPIO 27** |
| Interface pull-up for RX | 3V3 |

**Harley-Davidson J1850 diagnostic connector (4-pin)**

| Pin | Signal |
|---|---|
| 1 | not connected |
| 2 | GND |
| 3 | J1850 bus |
| 4 | +12 V (power) |

**How it works**

* **Transmit (GPIO 25).** GPIO 25 drives Q1 through R1 (1 kΩ). Q1's collector (R2 4.7 kΩ to +12 V) drives the
  base of Q2, an emitter follower fed from +12 V through R3 (220 Ω). The Zener Z1 (8.2 V) on Q2's emitter limits
  the drive level, and D1 (1N4148) puts it onto the J1850 line, so the bus is driven to about 7 V
  (the VPW "active" level) and is never pulled low by the interface.
  GPIO 25 **high** = Q1 on, Q2 off = bus passive. GPIO 25 **low** = bus active.
* **Boot pull-up (R7).** R7 (10 kΩ) from GPIO 25 to 3V3 holds Q1 on while the ESP32 is in reset or still booting
  and GPIO 25 is not driven yet. Without it, Q2 would drive the J1850 line to its active level until the firmware
  starts the VPW PHY.
* **Receive (GPIO 27).** The J1850 line is divided by R4 (47 kΩ) / R5 (10 kΩ) into the base of Q3. Q3's
  collector is pulled up to 3V3 by R6 (47 kΩ) and goes to GPIO 27. Bus active = Q3 on = GPIO 27 **low**.
* **LEDs.** R8 / LED1 on GPIO 2 and R9 / LED2 on GPIO 15 (330 Ω each), see *Common parts* above.

Both directions are therefore **inverted**. The firmware expects exactly this: the VPW PHY
(`src/vpw/driver/vpw_phy.cpp`) runs with inversion on for TX and RX, and idles GPIO 25 high. No setting is
needed for it.

**Parts list**

| Ref | Part |
|---|---|
| Q1, Q2, Q3 | BC548 (NPN) |
| R1 | 1 kΩ |
| R2 | 4.7 kΩ |
| R3 | 220 Ω |
| R4, R6 | 47 kΩ |
| R5, R7 | 10 kΩ |
| R8, R9 | 330 Ω |
| D1 | 1N4148 |
| Z1 | Zener 8.2 V |
| LED1, LED2 | LED (bus, status) |
| — | DC/DC module 12 V → 5 V |

Use **Settings → Hardware VPW test** to check the TX path with a scope and the loopback test before connecting
to a bike.

---

## Variant 2: CAN with TCAN332

![ESP32 TCAN332 CAN interface](hardware/esp32-can-tcan332.png)

The TI **TCAN332** is a 3.3 V CAN transceiver, so it runs from the ESP32 board's 3V3 and its logic levels match
the ESP32 directly. No level shifting, no extra parts.

| TCAN332 pin | Connects to |
|---|---|
| 1 TXD | ESP32 **GPIO 22** (CAN TX) |
| 4 RXD | ESP32 **GPIO 21** (CAN RX) |
| 3 VCC | ESP32 **3V3** |
| 2 GND | GND |
| 7 CANH | connector pin 1 |
| 6 CANL | connector pin 3 |
| 5, 8 | not connected |

**Harley-Davidson diagnostic connector (6-pin)**

| Pin | Signal |
|---|---|
| 1 | CAN High |
| 2 | GND |
| 3 | CAN Low |
| 5 | +12 V (power, to the DC/DC) |
| 4, 6 | not used |

In **Settings**, set *CAN transceiver chip* to **Plain transceiver (TX/RX only)**. The STB/EN/ERR pins are not
used.

---

## Variant 3: CAN with TJA1051T/3

![ESP32 TJA1051T/3 CAN interface](hardware/esp32-can-tja1051t3.png)

The NXP **TJA1051T/3** runs its bus side from **5 V** and has a separate **VIO** pin for the logic side. With VIO
at 3.3 V, its TXD/RXD levels match the ESP32 directly.

| TJA1051T/3 pin | Connects to |
|---|---|
| 1 TXD | ESP32 **GPIO 22** (CAN TX) |
| 4 RXD | ESP32 **GPIO 21** (CAN RX) |
| 3 VCC | **5 V** (DC/DC output, same as the ESP32 VIN) |
| 5 VIO | ESP32 **3V3** |
| 8 S (silent) | **GND** (normal mode, the transceiver may transmit) |
| 2 GND | GND |
| 7 CANH | connector pin 1 |
| 6 CANL | connector pin 3 |

The 6-pin connector wiring is the same as for the TCAN332. In **Settings**, set *CAN transceiver chip* to
**Plain transceiver (TX/RX only)**.

Use the **/3** version (with VIO). A TJA1051 without VIO puts out 5 V on RXD, which is too much for an ESP32 input.

---

## Other CAN transceivers

Any CAN transceiver with 3.3 V logic levels works the same way as the two above (TX on GPIO 22, RX on GPIO 21,
*Plain transceiver* in Settings). The **TJA1043** is also supported as a second option: set *CAN transceiver chip*
to **TJA1043** and wire its extra pins too.

| TJA1043 signal | ESP32 pin (default) |
|---|---|
| STB_N (standby, high = normal) | GPIO 19 |
| EN (high = normal) | GPIO 18 |
| ERR_N (low = fault) | GPIO 33 |

## Before you connect to a bike

* Check the connector pinout against your bike's wiring diagram. Pin numbering, wire colours and connector shells
  vary by model and year. With a multimeter: CAN H and CAN L idle at about 2.5 V; the J1850 line idles near 0 V
  and goes to about 7 V with traffic.
* CAN termination: the bike's bus is already terminated. Do not add a 120 Ω resistor on the tester side.
* Read the [Safety](../README.md#safety) section of the README.
