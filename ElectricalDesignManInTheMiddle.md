# StrideControl PCB Architecture & Hardware Fail-Safe Design

This document describes the StrideControl interface board for the Sportsmaster T610 treadmill. The board uses PC817 optocouplers for sensor level conditioning and buzzer sensing, an SP3232-based RS232-to-TTL interface for CSAFE, and an LTC4311 I²C rise-time accelerator for the ESP32-S3. **The PCB is not globally galvanically isolated:** treadmill sensor ground is bonded to System 0V. Buzzer return is kept floating relative to System 0V. Galvanic isolation of the CSAFE RS232 interface depends on the actual U4 module and must be verified before claiming an isolated RS232 ground domain.

## Table of Contents
- Bill of Materials (BOM)
1. Power Distribution & Grounding Architecture
2. Terminal Header Pinout (X1 & X2)
3. Optocoupler Input & Output Interfaces (U1–U3)
4. CSAFE RS232 Subsystem (SP3232)
5. I²C Bus Accelerator & IMU Interface (LTC4311)
6. ESP32-S3 Board Connectors (X2, X3, X4 & Control Leads)
7. Electrical Compatibility & Verification Notes

> **Connector naming:** Interface PCB headers `X1` and `X2` are distinct from ESP32 carrier board headers `X1` and `X2`.

---

## Bill of Materials (BOM)

- **MCU:** ESP32-S3 (WROOM-1 / DevKit)
- **U1 (PC817):** Optocoupler DIP-4, speed pulse level conditioning
- **U2 (PC817):** Optocoupler DIP-4, incline pulse level conditioning
- **U3 (PC817):** Optocoupler DIP-4, buzzer detection with floating input return
- **U4 (SP3232 module):** 5V RS232-to-TTL transceiver module, CSAFE; **galvanic isolation not assumed** without module-specific evidence
- **U5 (LTC4311):** I²C active terminator / rise-time accelerator breakout
- **C1:** 100 µF / 16V electrolytic capacitor, bulk decoupling on 5V rail
- **R1 (10 kΩ, 0.25W):** U1 LED current limiting, 11.4V idle signal (**Interface PCB R1**, separate from the **MitM board OE pull-down R1** used with TXS0108E).
- **R2 (1 kΩ, 0.25W):** U2 LED current limiting, 4.68V pulse
- **R3 (220 Ω, 0.25W):** U3 LED series resistor, part 1
- **R4 (220 Ω, 0.25W):** U3 LED series resistor, part 2; total 440 Ω
- **U3 buzzer input voltage:** The actual buzzer drive voltage has **not been established** here. Measure the voltage across the buzzer leads during activation (including polarity and peak voltage) before confirming U3 LED current and R3/R4 power ratings; do not assume 5V or 12V.
- **R5 (10 kΩ, 0.25W):** U1 collector pull-up to +3.3V
- **R6 (10 kΩ, 0.25W):** U2 collector pull-up to +3.3V
- **R7 (10 kΩ, 0.25W):** U3 collector pull-up to +3.3V
- **R8 (1 kΩ, 0.25W):** CSAFE RXD voltage-divider upper leg
- **R9 (2 kΩ, 0.25W):** CSAFE RXD divider lower leg, 2 × 1 kΩ in series
- **Connectors:** 2 × 12-pin screw terminal headers (Interface PCB X1 and X2)

---

## 1. Power Distribution & Grounding Architecture

### Power Rails
- **+5V (Red):** External USB enters Interface PCB **X1:12**, decoupled by **C1**, supplies U4 SP3232 module VCC (5V0), and routes via **X2:9** to ESP32 `5V/VIN`.
- **+3.3V (Blue):** ESP32 LDO supply enters at Interface PCB **X2:7** and feeds **R5–R7**, LTC4311 `VIN`/`EN`, and remote IMU via **X1:8**.

### Ground Domains and Isolation Boundaries
- **Common System 0V (Brown):** Interface PCB **X2:8** is the ESP32 GND reference. It bonds USB 0V (**X1:9**), **C1−**, treadmill sensor ground pin 2 (**X1:6**), U1/U2 pins 2 and 3, U3 output emitter pin 3, and U4 TTL GND (**X2:10**). The 10-pin IDC side-panel GND is also tied to this common reference. **U1/U2 therefore do not provide galvanic isolation between treadmill and ESP32**, despite using optocouplers; they provide pulse level conditioning and noise buffering.
- **Buzzer input return:** U3 cathode connects to treadmill buzzer (−) at **X2:1** and is not bonded to System 0V. The buzzer input circuit remains isolated from the U3 transistor output by the PC817 optical barrier, subject to component ratings and wiring.
- **RS232 reference (Brown-White):** **X1:2** connects to the U4 RS232-side reference and the PCB-side Cat6 shield. The shield is cut and insulated at the treadmill RJ45 end. **A standard SP3232 is not a galvanic isolator**: X1:2 must only be described as isolated from System 0V if U4 includes an independent isolation barrier (e.g., isolated DC/DC and signal isolators). Check the actual module schematic and unpowered continuity between **X1:2** and **X2:10** before asserting this separation.

---

## 2. Terminal Header Pinout (Interface PCB X1 & X2)

### X1 Header (Inputs / Treadmill / External Interfaces)

| Pin | Function | Direction | Signal Level | Wiring / Description |
| :---: | :--- | :---: | :---: | :--- |
| **X1:1** | Buzzer (+) | Input | Pulsed DC | Treadmill buzzer (+) → R3/R4 → U3 pin 1 (anode) |
| **X1:2** | RS232 GND | Reference | RS232 reference; isolation conditional | U4 RS232 ground + Cat6 shield at PCB end |
| **X1:3** | RS232 TXD | Output | ±5V to ±12V | U4 TXD pad → treadmill CSAFE RXD |
| **X1:4** | RS232 RXD | Input | ±5V to ±12V | Treadmill CSAFE TXD → U4 RXD pad |
| **X1:5** | Speed In | Input | 11.4V idle | Treadmill sensor pin 7 → R1 (10 kΩ) → U1 pin 1 |
| **X1:6** | Sensor GND | Reference | 0V | Treadmill sensor pin 2 → System 0V |
| **X1:7** | Incline In | Input | 4.68V logic | Treadmill sensor pin 11 → R2 (1 kΩ) → U2 pin 1 |
| **X1:8** | +3.3V Out | Output | +3.3V DC | IMU power over Cat6 |
| **X1:9** | USB 0V In | Reference | 0V | USB black → C1− and System 0V |
| **X1:10** | I²C SCL | Bidirectional | 3.3V logic | IMU Cat6 green → LTC4311 SCL |
| **X1:11** | I²C SDA | Bidirectional | 3.3V logic | IMU Cat6 orange → LTC4311 SDA |
| **X1:12** | +5V In | Input | +5.0V DC | USB red → C1+ and U4 5V0 |

### X2 Header (ESP32 Microcontroller & Power Routing)

| Pin | Function | Direction | Logic Level | ESP32 Pin / Description |
| :---: | :--- | :---: | :---: | :--- |
| **X2:1** | Buzzer (−) | Input | Floating | Treadmill buzzer (−) → U3 pin 2; **not** connected to ESP32/System 0V |
| **X2:2** | I²C SDA | Bidirectional | 3.3V CMOS | GPIO 47 (`ESP32 X1:3`) ↔ LTC4311 SDA |
| **X2:3** | I²C SCL | Bidirectional | 3.3V CMOS | GPIO 48 (`ESP32 X1:4`) ↔ LTC4311 SCL |
| **X2:4** | Buzzer Signal | Output | 3.3V active-low | GPIO 16 (`ESP32 X1:7`) ← U3 collector / R7 |
| **X2:5** | Incline Pulse | Output | 3.3V active-low | GPIO 14 (`ESP32 X1:5`) ← U2 collector / R6 |
| **X2:6** | Speed Pulse | Output | 3.3V active-low | GPIO 46 (`ESP32 X1:6`) ← U1 collector / R5 |
| **X2:7** | +3.3V In | Input | +3.3V DC | ESP32 3V3 (`ESP32 X1:2`), R5–R7/LTC4311/IMU supply |
| **X2:8** | 0V / GND | Reference | 0V | ESP32 GND (`ESP32 X1:10`), System 0V anchor |
| **X2:9** | +5V Out | Output | +5.0V DC | ESP32 5V/VIN (`ESP32 X1:1`), from C1+ |
| **X2:10** | SP3232 TTL GND | Reference | 0V | Bonded internally to X2:8; check U4 RS232-side isolation separately |
| **X2:11** | CSAFE RXD | Output | 3.3V UART TTL | GPIO 40 (`ESP32 X1:8`) ← R8/R9 divider midpoint |
| **X2:12** | CSAFE TXD | Input | 3.3V UART TTL | GPIO 17 (`ESP32 X1:9`) → U4 TTL RXD |

---

## 3. Optocoupler Input & Output Interfaces (U1–U3)

### Speed Pulse (U1 - PC817)
- **Input:** Treadmill pin 7 (11.4V idle) → **X1:5** → **R1 10 kΩ** → **U1 pin 1** (anode).
- **Common-ground bridge:** U1 pin 2 (cathode) and pin 3 (emitter) bridged across DIP gap → **System 0V X2:8**. This defeats galvanic separation between treadmill sensor and ESP32 ground.
- **Output:** U1 pin 4 (collector) pulled up by **R5 10 kΩ** to +3.3V (**X2:7**); signal to **X2:6**, **GPIO 46** via `ESP32 X1:6`, active-low pulses. GPIO 3 remains reserved for IDC `X3:15` / `O2_6`.

### Incline Pulse (U2 - PC817)
- **Input:** Treadmill pin 11 (4.68V pulse) → **X1:7** → **R2 1 kΩ** → **U2 pin 1** (anode).
- **Common-ground bridge:** U2 pin 2 (cathode) and pin 3 (emitter) bridged → **System 0V X2:8**.
- **Output:** U2 pin 4 (collector) pulled up by **R6 10 kΩ** to +3.3V (**X2:7**); signal to **X2:5**, **GPIO 14** via `ESP32 X1:5`, active-low pulses.

### Buzzer Detection (U3 - PC817)
- **Input:** Treadmill buzzer (+) → **X1:1** → **R3 220 Ω + R4 220 Ω** (440 Ω total) → **U3 pin 1** (anode).
- **Floating return:** Buzzer (−) → **X2:1** → **U3 pin 2** (cathode). Do not bond this return to System 0V; it preserves the low-side buzzer switching path and the U3 optical isolation boundary.
- **Output:** U3 pin 3 (emitter) to **System 0V X2:8**; pin 4 (collector) pulled up by **R7 10 kΩ** to +3.3V (**X2:7**); output **X2:4**, **GPIO 16**, active-low.

---

## 4. CSAFE RS232 Subsystem (SP3232)

- **Module:** U4, SP3232-based 5V RS232-to-TTL transceiver. **Do not label it galvanically isolated unless the actual module has a verified isolation barrier.** A bare SP3232 shares a ground reference between its interfaces.
- **RS232 treadmill side:** U4 TXD → **X1:3** → CSAFE RX; CSAFE TX → **X1:4** → U4 RXD; RS232 reference → **X1:2**. Cat6 shield terminates at the PCB and remains cut/insulated at treadmill RJ45.
- **TTL ESP32 side:** **GPIO 17** → **X2:12** → U4 TTL RXD. U4 TTL TXD (5V) → **R8 1 kΩ / R9 2 kΩ** divider → **X2:11** → **GPIO 40** (~3.3V).
- **Isolation verification required:** With power disconnected, measure continuity/resistance between **X1:2** and **X2:10** and inspect the U4 module design. Record whether the unpowered continuity test shows a direct connection or open circuit. A continuity test can reveal a direct ground bond, but absence of continuity alone does not prove rated galvanic isolation. Until confirmed, treat both sides as potentially common-ground.

---

## 5. I²C Bus Accelerator & IMU Interface (LTC4311)

- **LTC4311:** Connected in parallel with the I²C bus to improve rise times on the extended Cat6 run.
- **Enable:** `VIN` and `EN` bridged and tied to +3.3V (**X2:7**).
- **SDA:** IMU **X1:11** ↔ LTC4311 SDA ↔ **X2:2**, **GPIO 47**.
- **SCL:** IMU **X1:10** ↔ LTC4311 SCL ↔ **X2:3**, **GPIO 48**.
- **Shielding:** Unused Cat6 conductor pairs tied to **System 0V X2:8** as reference/shield conductors.

---

## 6. ESP32-S3 Board Connectors (X2, X3, X4 & Control Leads)

In addition to carrier-board **X1** (10-pin connector to Interface PCB **X2**):

- **Carrier X2 (2-pin E-Stop):** `X2:1` = **GPIO 18** (active-low); `X2:2` = **GND**.
- **Carrier X3 (16-pin IDC, TXS0108E):** `X3:1` = `3V3` (`VCCA`); `X3:2` = `GND`; `X3:3–7` = **GPIO 4, 7, 6, 41, 15** (`O1_0–O1_4`); `X3:8` = **GPIO 8** (passive INPUT reserve, TXS 1:A6); `X3:9–16` = **GPIO 5, 42, 10, 9, 12, 11, 3, 13** (`O2_0–O2_7`).
- **Loose leads:** **X5** (`MUTE` / `muteAll`, CD4066 / TXS) = **GPIO 45**; **X6** (`TXS OE`) = **GPIO 2**.
- **Carrier X4 (4-pin SN74HC4066N control):** `X4:1` = **GPIO 38** (Speed−, SW2 `2C`, pin 5); `X4:2` = **GPIO 39** (Speed+, SW1 `1C`, pin 13); `X4:3` = **GPIO 1** (Incline+, SW3 `3C`, pin 6); `X4:4` = **GPIO 21** (Incline−, SW4 `4C`, pin 12). Supply `VDD = 5V`; NC loops are closed/idle at `HIGH` and opened/pressed at `LOW`. **External 10 kΩ pull-downs on GPIO 38, 39, 1 and 21 hold the switch controls LOW (loops open) during boot, until `ConsoleInterface::begin()` drives them HIGH.**

### 10-Pin IDC Pass-Through Module (Side Panel ↔ Console Mainboard)

| IDC Pin | Signal | Routing / Connection |
| :---: | :--- | :--- |
| **1** | +5V | Direct bypass + SN74HC4066N pin 14 (`VDD`) |
| **2** | GND | Direct bypass + SN74HC4066N pin 7 (`VSS`), ESP32 GND (`X1:10` / `X2:2`), external 5V GND |
| **3** | NC / Unused | Direct bypass |
| **4** | Incline+ (NC) | Series cut through SW3 (pins 8 & 9, ctrl pin 6 / `3C` ← `X4:3`, GPIO 1) |
| **5** | Stop / Pause (NC) | Direct bypass, uninterrupted |
| **6** | Speed+ (NC) | Series cut through SW1 (pins 1 & 2, ctrl pin 13 / `1C` ← `X4:2`, GPIO 39) |
| **7** | Speed− (NC) | Series cut through SW2 (pins 4 & 3, ctrl pin 5 / `2C` ← `X4:1`, GPIO 38) |
| **8** | Quick Start | Direct bypass to panel |
| **9** | Incline− (NC) | Series cut through SW4 (pins 11 & 10, ctrl pin 12 / `4C` ← `X4:4`, GPIO 21) |
| **10** | E-Stop | Direct bypass + divider (10 kΩ series / 20 kΩ to GND, ~3.33V) to carrier `X2:1` (GPIO 18) |

---

## 7. Electrical Compatibility & Verification Notes

### SN74HC4066N logic-high margin at 5V
The SN74HC4066N runs at **5.0V** while the ESP32-S3 control GPIOs provide approximately **3.3V HIGH**. For 74HC CMOS inputs, the guaranteed high threshold can be approximately **0.7 × VCC = 3.5V** at 5V supply, leaving 3.3V below the guaranteed threshold. A circuit may work in typical conditions without meeting worst-case datasheet limits. **Verify the actual device datasheet and temperature/voltage margins**; if needed, use a compatible **74HCT4066** with TTL-compatible input thresholds (verify package/pinout and electrical characteristics before substitution), or suitable level shifting.

### GPIO 46 strapping / download mode
**GPIO 46** is used for speed input and is pulled up by **R5 = 10 kΩ**. On ESP32-S3, GPIO 46 is a strapping pin, so its level may affect entry into the ROM download/boot mode when **GPIO 0 is LOW**. If manual flashing with BOOT held fails, temporarily disconnect **Interface PCB X2:6 / carrier X1:6** to remove the pull-up and retry. Check the ESP32-S3 boot-strapping requirements for the actual board revision.

### Items requiring physical confirmation
1. **U4 isolation:** Confirm whether the installed SP3232 module contains real galvanic isolation; do not infer this from separate RS232/TTL ground labels.
2. **4066 control:** Confirm reliable HIGH/LOW switching at 5V supply across expected operating conditions, or resolve the logic-level margin.
3. **Flashing:** Confirm GPIO 46 pull-up does not interfere with the intended service/programming workflow.

The pin assignments and resistor values above reflect the provided wiring specification; they have not been independently checked against a schematic, physical PCB, or live repository in this document revision.
