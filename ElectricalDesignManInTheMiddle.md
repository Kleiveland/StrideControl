# StrideControl Hardware & PCB Architecture Guide

This document defines the physical hardware architecture for the **Sportsmaster T610 / Runfit 99** treadmill interface, covering both the **current verified prototype** and the **target 2-board custom PCB design** (THT-friendly for hand-soldering).

> **Isolation Disclaimer:** The prototype interface board is **not globally galvanically isolated**. Treadmill sensor ground (`Pin 2`) and 10-pin IDC ground are bonded to System 0V. Only the buzzer input return (`U3`) is kept floating relative to System 0V. Galvanic isolation of the CSAFE RS232 interface (`U4`) depends on the specific transceiver module installed and must be verified physically.
>
> **Terminology & Connector Naming:**
> - The 16-pin ribbon cable between the touch keypad and console board carries 5 scanner/phase lines (`O1`) and 8 keypad return lines (`O2`).
> - Interface PCB headers **`X1` and `X2`** (12-pin) are distinct from ESP32 carrier board headers **`X1` and `X2`**.

## Table of Contents
1. [Verified T610 Harness Measurements](#1-verified-t610-harness-measurements)
2. [ESP32-S3-N16R8 GPIO Mapping (Verified)](#2-esp32-s3-n16r8-gpio-mapping-verified)
3. [Prototype Bill of Materials (BOM)](#3-prototype-bill-of-materials-bom)
4. [Power Distribution, Ground Domains & Isolation](#4-power-distribution-ground-domains--isolation)
5. [Prototype Terminal Headers & Subsystems](#5-prototype-terminal-headers--subsystems)
6. [Electrical Compatibility & Verification Notes](#6-electrical-compatibility--verification-notes)
7. [Target Custom 2-Board PCB Design (THT + SOIC-20)](#7-target-custom-2-board-pcb-design-tht--soic-20)

---

## 1. Verified T610 Harness Measurements

### 1.1 Mainboard Cable (12-Pin JST-XH, Right Side of Console)
- **Black:** +11.75 V DC constant | **Brown / Pin 2:** 0 V reference
- **Pin 6 & Pin 12:** +5.0 V DC constant
- **Pin 7 (Speed):** 11.4 V at rest; 8.97 Hz @ 10 km/h, 22.3 Hz @ 25 km/h
- **Pin 11 (Incline):** 4.682 V at rest; ~394 Hz while moving
- **Pin 10:** 0.09 V at rest (unused)

### 1.2 Side-Panel 10-Pin IDC Cable (Left Side of Console)

| IDC Pin | Signal | Type | Routing / Connection |
| :---: | :--- | :--- | :--- |
| **1** | `+5V` | Power | Direct bypass + `SN74HC4066N` pin 14 (`VDD`) on prototype |
| **2** | `GND` | Ground | Direct bypass + `SN74HC4066N` pin 7 (`VSS`), ESP32 GND (`X1:10` / `X2:2`), ext. 5V GND |
| **3** | `NC` | Unused | Direct bypass |
| **4** | `Incline +` | NC loop | Series cut via SW3 (pins 8 & 9, ctrl pin 6 / `3C` ← `X4:3`, **GPIO 1**) / PhotoMOS 3 |
| **5** | `Stop / Pause` | NC loop | Direct bypass (never interrupted) |
| **6** | `Speed +` | NC loop | Series cut via SW1 (pins 1 & 2, ctrl pin 13 / `1C` ← `X4:2`, **GPIO 39**) / PhotoMOS 1 |
| **7** | `Speed -` | NC loop | Series cut via SW2 (pins 4 & 3, ctrl pin 5 / `2C` ← `X4:1`, **GPIO 38**) / PhotoMOS 2 |
| **8** | `Quick Start` | NO / Panel | Direct bypass |
| **9** | `Incline -` | NC loop | Series cut via SW4 (pins 11 & 10, ctrl pin 12 / `4C` ← `X4:4`, **GPIO 21**) / PhotoMOS 4 |
| **10** | `E-Stop` | Safety | Direct bypass + 10 kΩ series / 20 kΩ to GND divider (~3.33 V) → carrier `X2:1` (**GPIO 18**) |

---

## 2. ESP32-S3-N16R8 GPIO Mapping (Verified)

| Signal | GPIO | Direction / Notes |
| --- | ---: | --- |
| Keypad scanner (`O1[0..4]`) | `4, 7, 6, 41, 15` | Read-only scanner phase inputs (`GPIO 8` passive `INPUT` reserve on `TXS 1:A6`) |
| Keypad return (`O2[0..7]`) | `5, 42, 10, 9, 12, 11, 3, 13` | Bidirectional return bus (atomic register bank writes; GPIO 3 reserved for `O2_6`) |
| `MUTE` (`X5`) | `45` | Isolates physical keypad return lines during injection |
| `TXS OE` (`X6`) | `2` | Level-shifter Output Enable (10 kΩ pull-down to GND) |
| `Buzzer ACK` | `16` | Active-low optocoupler input (`U3`, 10 kΩ pull-up to 3.3 V) |
| `Speed Sensor` | `46` | Active-low optocoupler input (`U1`, 10 kΩ pull-up to 3.3 V). *Strapping pin—see Section 6.* |
| `Incline Sensor` | `14` | Active-low optocoupler input (`U2`, 10 kΩ pull-up to 3.3 V) |
| `Speed -` / `Speed +` | `38` / `39` | Carrier `X4:1` / `X4:2` side-panel NC loop control |
| `Incline +` / `Incline -` | `1` / `21` | Carrier `X4:3` / `X4:4` side-panel NC loop control |
| `CSAFE TX / RX` | `17` / `40` | 9600 baud UART via `SP3232` (`R8` 1 kΩ / `R9` 2 kΩ divider on RX) |
| `I2C SDA / SCL` | `47` / `48` | `LSM6DSOX` IMU via `LTC4311` active terminator |
| `E-Stop` | `18` | Active-low safety lanyard monitor (carrier `X2:1`, internal pull-up) |

---

## 3. Prototype Bill of Materials (BOM)

- **MCU:** ESP32-S3 (WROOM-1 / DevKit)
- **U1 (PC817):** Optocoupler DIP-4, speed pulse level conditioning
- **U2 (PC817):** Optocoupler DIP-4, incline pulse level conditioning
- **U3 (PC817):** Optocoupler DIP-4, buzzer detection with floating input return
- **U4 (SP3232 module):** 5 V RS232-to-TTL transceiver module, CSAFE *(galvanic isolation not assumed without module-specific evidence)*
- **U5 (LTC4311):** I²C active terminator / rise-time accelerator breakout
- **Keypad MitM & Switches:** 2× `TXS0108E`, 2× `CD4066B`, 1× `SN74HC4066N`
- **C1:** 100 µF / 16 V electrolytic capacitor, bulk decoupling on 5 V rail
- **Resistors (0.25 W):**
  - **R1 (10 kΩ):** U1 LED current limiting for 11.4 V idle signal *(Interface PCB R1, separate from MitM board OE pull-down)*
  - **R2 (1 kΩ):** U2 LED current limiting for 4.68 V pulse
  - **R3 (220 Ω) + R4 (220 Ω):** U3 LED series resistors (440 Ω total). *Note: Actual buzzer drive voltage has not been measured; verify peak voltage and polarity before finalizing U3 LED current and resistor power rating.*
  - **R5, R6, R7 (10 kΩ each):** Collector pull-ups to +3.3 V for U1, U2, and U3
  - **R8 (1 kΩ) / R9 (2 kΩ, 2× 1 kΩ series):** CSAFE RXD 5 V → 3.3 V voltage divider
- **Connectors:** 2× 12-pin screw terminal headers (Interface PCB `X1` and `X2`), carrier headers `X1–X4`, 16P/10P IDC

---

## 4. Power Distribution, Ground Domains & Isolation

### Power Rails
- **+5V (Red):** External USB enters Interface PCB **X1:12**, decoupled by **C1**, supplies `U4` SP3232 VCC (`5V0`), and routes via **X2:9** to ESP32 `5V/VIN`.
- **+3.3V (Blue):** ESP32 LDO supply enters at Interface PCB **X2:7** and feeds **R5–R7**, `LTC4311` `VIN`/`EN`, and remote IMU via **X1:8**.

### Ground Domains & Isolation Boundaries
- **Common System 0V (Brown):** Anchored at Interface PCB **X2:8** (ESP32 GND). Bonds USB 0V (**X1:9**), **C1(−)**, treadmill sensor ground Pin 2 (**X1:6**), `U1`/`U2` pins 2 and 3, `U3` emitter pin 3, `U4` TTL GND (**X2:10**), and 10-pin IDC GND. **U1 and U2 therefore act as opto-coupled level shifters/noise buffers, not galvanic isolators.**
- **Buzzer Input Return (Floating):** `U3` cathode connects to treadmill buzzer (−) at **X2:1** and is **not** bonded to System 0V. Preserves low-side buzzer switching and the optical isolation barrier.
- **RS232 Reference (Brown-White):** **X1:2** connects to `U4` RS232-side ground and PCB-side Cat6 shield (shield cut and insulated at treadmill RJ45 end). A standard `SP3232` shares ground internally; treat **X1:2** as potentially common-ground with **X2:10** unless module-specific isolation is verified.

---

## 5. Prototype Terminal Headers & Subsystems

### 5.1 Interface PCB `X1` Header (12-Pin External / Treadmill)

| Pin | Function | Direction | Signal Level | Wiring / Description |
| :---: | :--- | :---: | :---: | :--- |
| **X1:1** | Buzzer (+) | Input | Pulsed DC | Treadmill buzzer (+) → R3/R4 (440 Ω) → U3 pin 1 (anode) |
| **X1:2** | RS232 GND | Reference | Conditional | U4 RS232 ground + Cat6 shield at PCB end |
| **X1:3** | RS232 TXD | Output | ±5 V to ±12 V | U4 TXD pad → treadmill CSAFE RXD |
| **X1:4** | RS232 RXD | Input | ±5 V to ±12 V | Treadmill CSAFE TXD → U4 RXD pad |
| **X1:5** | Speed In | Input | 11.4 V idle | Treadmill pin 7 → R1 (10 kΩ) → U1 pin 1 |
| **X1:6** | Sensor GND | Reference | 0 V | Treadmill pin 2 → System 0V |
| **X1:7** | Incline In | Input | 4.68 V logic | Treadmill pin 11 → R2 (1 kΩ) → U2 pin 1 |
| **X1:8** | +3.3V Out | Output | +3.3 V DC | IMU power over Cat6 |
| **X1:9** | USB 0V In | Reference | 0 V | USB black → C1(−) and System 0V |
| **X1:10** | I²C SCL | Bidirectional | 3.3 V logic | IMU Cat6 green → LTC4311 SCL |
| **X1:11** | I²C SDA | Bidirectional | 3.3 V logic | IMU Cat6 orange → LTC4311 SDA |
| **X1:12** | +5V In | Input | +5.0 V DC | USB red → C1(+) and U4 5V0 |

### 5.2 Interface PCB `X2` Header (12-Pin to ESP32 Carrier)

| Pin | Function | Direction | Logic Level | ESP32 Pin / Description |
| :---: | :--- | :---: | :---: | :--- |
| **X2:1** | Buzzer (−) | Input | Floating | Treadmill buzzer (−) → U3 pin 2; **not** connected to ESP32 / 0V |
| **X2:2** | I²C SDA | Bidirectional | 3.3 V CMOS | **GPIO 47** (`ESP32 X1:3`) ↔ LTC4311 SDA |
| **X2:3** | I²C SCL | Bidirectional | 3.3 V CMOS | **GPIO 48** (`ESP32 X1:4`) ↔ LTC4311 SCL |
| **X2:4** | Buzzer Signal | Output | 3.3 V active-low | **GPIO 16** (`ESP32 X1:7`) ← U3 collector / R7 |
| **X2:5** | Incline Pulse | Output | 3.3 V active-low | **GPIO 14** (`ESP32 X1:5`) ← U2 collector / R6 |
| **X2:6** | Speed Pulse | Output | 3.3 V active-low | **GPIO 46** (`ESP32 X1:6`) ← U1 collector / R5 |
| **X2:7** | +3.3V In | Input | +3.3 V DC | ESP32 3V3 (`ESP32 X1:2`), supplies R5–R7, LTC4311, IMU |
| **X2:8** | 0V / GND | Reference | 0 V | ESP32 GND (`ESP32 X1:10`), System 0V anchor |
| **X2:9** | +5V Out | Output | +5.0 V DC | ESP32 5V/VIN (`ESP32 X1:1`), from C1(+) |
| **X2:10** | SP3232 TTL GND | Reference | 0 V | Bonded internally to X2:8 |
| **X2:11** | CSAFE RXD | Output | 3.3 V UART TTL | **GPIO 40** (`ESP32 X1:8`) ← R8/R9 divider midpoint |
| **X2:12** | CSAFE TXD | Input | 3.3 V UART TTL | **GPIO 17** (`ESP32 X1:9`) → U4 TTL RXD |

### 5.3 Optocouplers (`U1–U3`, 3× PC817)
- **U1 (Speed):** `X1:5` → `R1` (10 kΩ) → `U1:1`. `U1:2` & `U1:3` bridged to System 0V (`X2:8`). `U1:4` pulled up by `R5` (10 kΩ) to +3.3 V → `X2:6` → **GPIO 46**.
- **U2 (Incline):** `X1:7` → `R2` (1 kΩ) → `U2:1`. `U2:2` & `U2:3` bridged to System 0V (`X2:8`). `U2:4` pulled up by `R6` (10 kΩ) to +3.3 V → `X2:5` → **GPIO 14**.
- **U3 (Buzzer):** `X1:1` → `R3+R4` (440 Ω) → `U3:1`. Floating return `X2:1` → `U3:2`. `U3:3` to System 0V (`X2:8`). `U3:4` pulled up by `R7` (10 kΩ) to +3.3 V → `X2:4` → **GPIO 16**.

### 5.4 CSAFE (`SP3232`) & I²C (`LTC4311`)
- **SP3232 (`U4`):** RS232 TXD/RXD on `X1:3`/`X1:4`; TTL RXD from **GPIO 17** (`X2:12`); TTL TXD (5 V) via `R8` (1 kΩ) / `R9` (2 kΩ) → `X2:11` → **GPIO 40**.
- **LTC4311 (`U5`):** `VIN` and `EN` bridged to +3.3 V (`X2:7`). Connected in parallel across SDA (**GPIO 47**) and SCL (**GPIO 48**). Unused Cat6 pairs tied to System 0V (`X2:8`).

### 5.5 ESP32-S3 Carrier Connectors (`X2–X6`) & Keypad MitM
- **Carrier `X2` (E-Stop):** `X2:1` = **GPIO 18**, `X2:2` = `GND`.
- **Carrier `X3` (16-Pin IDC, `2× TXS0108E` + `2× CD4066B`):** `X3:1` = `3V3`, `X3:2` = `GND`, `X3:3–7` = **GPIO 4, 7, 6, 41, 15** (`O1_0–O1_4`), `X3:8` = **GPIO 8** (reserve), `X3:9–16` = **GPIO 5, 42, 10, 9, 12, 11, 3, 13** (`O2_0–O2_7`).
- **Loose Control Leads:** **`X5`** (`MUTE`, 10 kΩ pull-up to 5 V) = **GPIO 45**; **`X6`** (`TXS OE`, 10 kΩ pull-down to GND to prevent latch-up) = **GPIO 2**.
- **Carrier `X4` (4-Pin `SN74HC4066N` Control):** `X4:1` = **GPIO 38** (Speed−), `X4:2` = **GPIO 39** (Speed+), `X4:3` = **GPIO 1** (Incline+), `X4:4` = **GPIO 21** (Incline−). `VDD = 5 V`; `HIGH` = closed/idle, `LOW` = open/press. External 10 kΩ pull-downs hold switches `LOW` (open) during boot until `ConsoleInterface::begin()` drives them `HIGH`.

---

## 6. Electrical Compatibility & Verification Notes

1. **`SN74HC4066N` Logic-High Margin at 5 V:** Guaranteed CMOS $V_{IH} \approx 0.7 \times V_{CC} = 3.5\text{ V}$ at 5 V supply, while ESP32-S3 outputs ~3.3 V. Usually works at room temperature, but falls outside worst-case datasheet limits. Use a pin-compatible **`SN74HCT4066N`** (TTL threshold 2.0 V) if switching becomes unstable (replaced by Form B PhotoMOS on the custom PCB).
2. **`GPIO 46` Strapping Pin:** Pulled up to 3.3 V by `R5` (10 kΩ). If manual flashing with `BOOT` (`GPIO 0` LOW) fails, temporarily disconnect **Interface PCB `X2:6` / carrier `X1:6`**.
3. **Physical Verification Checklist:**
   - Measure unpowered continuity between **`X1:2`** and **`X2:10`** and inspect `U4` to confirm whether CSAFE is truly isolated or common-ground.
   - Measure buzzer peak voltage and polarity during activation to verify `R3`/`R4` (440 Ω) sizing.
   - Confirm reliable `SN74HC4066N` switching across operating temperatures and verify `GPIO 46` does not block flashing.

---

## 7. Target Custom 2-Board PCB Design (THT + SOIC-20)

Splits the production hardware into two hand-solderable PCBs connected via shielded Cat6 to eliminate breadboard wiring, improve noise immunity, and achieve **true fail-passive operation** when USB 5 V is lost.

### 7.1 Board 1 — Left Main Interface Board (Next to 16P & 10P IDC)
- **ESP32-S3 DevKit** on THT female pin headers.
- **16P IDC Keypad Bus MitM:**
  - **Scanner (`O1`, 5 V → 3.3 V):** `SN74LVC245A` (SOIC-20), powered from 3.3 V only (5 V-tolerant inputs with $I_{\text{off}}$; eliminates latch-up).
  - **Return (`O2`, Bidirectional):** `SN74LVC8T245` (SOIC-20), deterministic `DIR` + `/OE` with $I_{\text{off}}$ protection.
  - **Keypad `MUTE` Switch:** `SN74CBT3245C` (SOIC-20), powered from treadmill +5 V with 10 kΩ pull-down on `/OE` → guaranteed closed (~5 Ω pass-through) if ESP32 loses power or crashes.
- **10P IDC Side Panel + E-Stop:**
  - **4× Form B (Normally Closed) PhotoMOS Relays** (`TLP4176G` or `AQY412EH`, DIP-4): Guaranteed **closed** at 0 mA (unpowered/booting/crashed), opened cleanly by driving GPIO `HIGH` (~3–5 mA via series resistor). Provides full galvanic isolation.
  - E-Stop 10 kΩ / 20 kΩ voltage divider to **GPIO 18**.
- **Sensors, CSAFE & I²C:**
  - `U1–U3` (`PC817` DIP-4) placed close to ESP32 so long runs carry current-driven LED signals.
  - Pin-header sockets for `SP3232` and `LTC4311` modules; dedicated shielded Cat6 entry for deck IMU.

### 7.2 Board 2 — Right Sensor-Tap Board (On 12P JST-XH)
- 100% passive pass-through board: **2× 12-pin JST-XH 2.54 mm** (straight 1:1 copper pass-through; verify cable crimping before layout) + **1× Shielded RJ45 Jack** tapping sensors to Board 1.

### 7.3 Inter-Board Cat6 S/FTP Cable Pinout (RJ45)
Use a distinct cable color / silkscreen label to prevent confusion with CSAFE RJ45. Terminate shield to System 0V **on Board 1 only**.

| Twisted Pair | Signal A | Signal B | Notes |
| --- | --- | --- | --- |
| **Pair 1** | `Speed (Pin 7)` | `Sensor GND` | 11.4 V current-driven into `U1` on Board 1 |
| **Pair 2** | `Incline (Pin 11)` | `Sensor GND` | 4.68 V current-driven into `U2` on Board 1 |
| **Pair 3** | `Buzzer (+)` *(or +5V)* | `Buzzer (-)` *(or GND)* | Keeps floating buzzer loop isolated & twisted |
| **Pair 4** | `+5V` | `GND` | Power feed (parallels Pair 3 if buzzer is on left) |

### 7.4 Assembly Strategy (THT + SOIC-20)
- **100% THT:** All 0.25 W resistors, capacitors, `PC817` (DIP-4), `TLP4176G`/`AQY412EH` (DIP-4), IDC/JST/RJ45 connectors, and module sockets.
- **SOIC-20 (1.27 mm pitch) only:** `SN74LVC245A`, `SN74LVC8T245`, and `SN74CBT3245C` (hand-solderable with flux or on DIP-20 adapters).
- Include labeled test points (`TP`) for `O1`, `O2`, `MUTE`, `Speed`, `Incline`, `Buzzer`, `3.3V`, `5V`, and `GND`.
```[cite: 1]
