# StrideControl Technical Design Guide

## What StrideControl Is (and Is Not)

**StrideControl** is a safe, reversible ESP32-S3 overlay for the **Sportsmaster T610 / Runfit 99** treadmill. Because a console-mounted tablet physically covers the original display, StrideControl provides a modern web interface and Bluetooth telemetry while leaving the treadmill's own motor controller and safety logic completely intact.

**What it does:**

* Hosts local web interfaces (`tablet.html` for running, `index.html` for workout planning/history, `service.html` for commissioning).
* Controls speed (0.8–25.0 km/h) and incline (0.0–15.0% in 0.1% steps) via the 16-pin keypad ribbon cable and the 10-pin side-panel switch loops.
* Measures physical belt speed, tracks incline via pulse integration + IMU verification, and detects runner presence/cadence.
* Parses machine state over CSAFE and broadcasts Bluetooth **FTMS** and **RSC** telemetry.
* Keeps the 16-pin keypad bus (`O2`/`MUTE`) **fail-passive** on ESP32 reset/power-loss and leaves the physical E-stop untouched. **Prototype caveat (`HARDWARE.md`):** the `X4` side-panel NC loops (`SN74HC4066N` on GPIO `38, 39, 1, 21`) are *not* fail-passive when the ESP32 is unpowered; during boot, `setup()` pre-initializes all 4 `X4` pins `HIGH` before `OUTPUT` to shrink the open-loop window to `< 10 ms`.

**What it does not do:**

* It **never** replaces the mainboard, regulates motor torque/acceleration, or bypasses the physical E-stop.
* It **never** starts the belt from standstill (physical Quick Start on the console is always required).
* Observation modules (`RunnerDynamics`, `InclineVerifier`) **never** issue control commands. `FtmsService` only relays external BLE `0x03` incline requests over a fixed-size queue to `ControlRuntime` (Core 1), which is the sole authority for accepting/rejecting motor commands.

> **Related Documents:**
>
> * Physical wiring, GPIO headers, electrical caveats, and the custom 2-board PCB design live in **`HARDWARE.md`**.
> * AI development workflow, evidence levels, and test/replay rules live in **`AGENTS.md`**.

---

## 1. System Architecture & State Ownership

```text
Hardware Interfaces (Console, Speed, Incline, IMU, CSAFE, BLE HR)
        |
        v
Analysis & Calibration (RunnerDynamics, SpeedCalibration, InclineVerifier)
        |
        v
ApplicationOrchestrator  -->  ApplicationSnapshot (read-only telemetry DTO)
        |
        v
Domain Models (SystemManager, TreadmillController, WorkoutSession, MaintenanceService)
        |
        v
Services & UI (RscService, FtmsService, HeartRateService, WebServerManager, Embedded Gzip Web-UI)
```

### Authoritative Ownership (Single Source of Truth)

Higher layers consume read-only snapshots and never create competing state.

| State / Responsibility | Authoritative Owner | Notes |
| --- | --- | --- |
| Measured physical belt speed | `SpeedSensor` | Derived from Pin 7 pulses; distinct from requested/commanded speed. |
| Command-to-speed correction | `SpeedCalibration` | Pure logic; maps desired physical speed to treadmill command. |
| Tracked physical incline | `InclineSensor` | Homed pulse integration (0.0–15.0%). |
| Incline angle verification | `InclineVerifier` | Observational IMU drift check only. |
| Runner presence, cadence, runner speed & distance | `RunnerDynamics` | Gates FTMS/RSC speed and validated distance when on side rails. |
| Mechanical belt distance & run time | `MaintenanceService` | Includes empty-belt / side-rail running; persisted for lubrication. |
| Machine state (CSAFE) | `CsafeInterface` | 9600 baud 8-N-1 parser. |
| Heart rate telemetry | `HeartRateClient` | Managed under `BleManager`. |
| Keypad bus injection, buzzer ACK, CLR recovery | `ConsoleInterface` | Owns 16-pin keypad bus timing and 10-pin side-panel switches. |
| Command validation & dispatch | `TreadmillController` | Applies `SpeedCalibration` and tracks completion. |
| Workout lifecycle, intervals, pause/resume | `WorkoutSession` | Consumes snapshots; never starts belt from standstill. |
| Persistent config & atomic storage | `SettingsService` | NVS + LittleFS (`/config/settings.json`). |
| HTTP routing & API serialization | `WebServerManager` | Stateless presentation bridge. |

### Real-Time & Core Isolation

* **Core 0:** Wi-Fi, WebServer, LittleFS, BLE (`BleManager`, `HeartRateClient`, `RscService`, `FtmsService`), logging, IMU/cadence.
* **Core 1:** Keypad bus injection, panel monitoring, command execution, watchdog.
* **ISRs:** Minimal and non-blocking (timestamping and glitch rejection only; no logging, UI, or I/O).
* **Testbench Isolation:** The hardware-in-the-loop simulator (`TreadmillSimulatorComposite`, `simulator.html`, `http://stridecontrol.local`) is compile-time segregated behind `STRIDECONTROL_TESTBENCH`. Production (`esp32-s3-devkitc-1`) uses `http://sportsmaster.local`.

---

## 2. 16-Pin Keypad Bus Protocol & Command Injection

See **`HARDWARE.md`** for exact GPIO assignments, level shifting, and isolation circuits.

> **Terminology Note:** The 16-pin ribbon cable between the touch keypad and the console board carries 5 scanner/phase lines and 8 keypad return lines. In firmware and this guide, these are referred to by the internal project labels **`O1`** (5-bit scanner bus, read-only) and **`O2`** (8-bit return bus, bidirectional).

### 2.1 Verified Scanner Phases (`O1`) & Return Baseline (`O2`)

During injection, the ESP32 isolates the physical keypad return sources (`MUTE` LOW) and continuously emulates the complete return baseline (`O2`) atomically across GPIO register banks.

| Phase | Scanner (`O1`) | Normal Return Baseline (`O2`) |
| --- | ---: | ---: |
| Phase A | `0x0F` | `0x80` |
| Phase B | `0x17` | `0x80` |
| Phase C | `0x1B` | `0x80` |
| Phase D | `0x1D` | `0xC0` |
| Idle | `0x1F` | `0x00` for first $1200\ \mu\text{s}$, then `0xFF` |

### 2.2 Ownership Transitions

* **Acquire:** Preload baseline $\rightarrow$ assert `MUTE` LOW $\rightarrow$ enable `O2` outputs atomically.
* **Release (in fresh IDLE):** Return `O2` to input atomically $\rightarrow$ wait $50\ \mu\text{s}$ $\rightarrow$ release `MUTE` HIGH $\rightarrow$ wait $150\text{ ms}$ before side-panel switches (`X4`) or passive monitoring resume.

### 2.3 Verified Button Matrix

* **Active via 16-pin keypad bus (`O2`):** Instant Speed, Instant Incline, Num0–Num9, CLR, Enter.
* **Active via 10-pin side-panel switches (`X4`, NC loops):** Speed+, Speed-, Incline+, Incline-.
* **Passive Only (Phase D, 12 ms stability / 35 ms release, 2 ms poll):** Quick Start, Stop, Speed+/-, Incline+/-. No Phase D command is actively injected via `O2`.
  * *Matrix Decoding Limitation:* `ConsoleInterface::decodePhysical()` intentionally decodes only `PHASE_D` (`0x1D`). Numeric keypad keys (`0–9`, `InstantSpeed`, `Enter`, `CLR`) sit on rapidly scanned `PHASE_A/B/C` lines that cannot be passively decoded reliably at `passivePollMs = 2 ms` without false positives (and are physically covered by the mounted tablet). Manual numeric keypad input while the tablet is removed will therefore not invalidate `speedCommandTrustedForLearning` automatically.

| Function | `O1` | `O2` | Mode |
| --- | ---: | ---: | --- |
| Instant Incline | `0x0F` | `0xC0` | Active `O2` |
| CLR | `0x0F` | `0x81` | Active `O2` |
| Num 1 / 4 / 7 / 5 / 8 | `0x0F` | `0x82` / `0x84` / `0x88` / `0x90` / `0xA0` | Active `O2` |
| Instant Speed | `0x17` | `0xC0` | Active `O2` |
| Enter | `0x17` | `0x88` | Active `O2` |
| Num 6 / 3 / 2 / 0 | `0x17` | `0x82` / `0x84` / `0x90` / `0xA0` | Active `O2` |
| Num 9 (preload / active) | `0x17` / `0x1B` | `0x81` / `0x81` | Active `O2` |
| Speed+ / Speed- | `0x1D` | `0xC4` / `0xC8` | Passive `O2`; active via `X4` |
| Incline+ / Incline- | `0x1D` | `0xC1` / `0xE0` | Passive `O2`; active via `X4` |
| Quick Start / Stop | `0x1D` | `0xD0` / `0xC2` | Passive only |

### 2.4 Timing, Buzzer ACK & CLR Recovery

| Parameter | Value | Parameter | Value |
| --- | ---: | --- | ---: |
| Digit / Enter / CLR hold | $82\text{ ms}$ | ACK timeout | $450\text{ ms}$ |
| Digit pause | $50\text{ ms}$ | Retry cooldown | $300\text{ ms}$ |
| Instant hold / post-pause | $90 / 100\text{ ms}$ | Local retry per digit | Max 1 (`NO_RESPONSE` only) |
| Pre-Enter / Enter pause | $50 / 50\text{ ms}$ | Full sequence restarts | Max 2 (1 CLR each) |
| Post-CLR pause | $300\text{ ms}$ | Sync / IDLE / Phase WD | $30 / 30 / 35\text{ ms}$ |
| `X4` switch hold / pause | $50 / 35\text{ ms}$ | `O2`/MUTE / `O2`-to-`X4` | $50\ \mu\text{s}$ / $150\text{ ms}$ |

* **Buzzer ACK & Fixed-Duration Hold:** Requires a newer sequence with `event.startUs >= pressStartUs` and a single normal segment (`NORMAL_SINGLE`; `Enter` also accepts `NORMAL_LONG <= 250 ms`). `PHASE_A` buttons (`InstantIncline`, `1, 4, 5, 7, 8`) preload during `IDLE` from scan cycle #1 (`instantHoldMs = 90 ms`, `firstDigitHoldMs = 120 ms`). `pressOwned()` holds for the configured `holdMs` before releasing on phase exit (buzzer-aware early release was removed after physical T610 testing showed occasional missed digits).
* **Retry Policy:** Only an unambiguous `NO_RESPONSE` permits one direct retry (mode selection also retries `MERGED_MULTI`). `NORMAL_LONG` ($> 110\text{ ms}$, except `Enter` $\le 250\text{ ms}$), `MERGED_MULTI`, `DISTINCT_MULTI`, `EDGE_LOSS`, or `INVALID` trigger **CLR recovery**: stop sequence $\rightarrow$ send `CLR` once $\rightarrow$ verify `NORMAL_SINGLE` ($\approx 100.7\text{ ms}$) $\rightarrow$ restart full sequence. If CLR fails, abort and return `CLEAR_FAILED`. Never send `Enter` after an unverified sequence.

### 2.5 Command Execution Paths

1. **Side-Panel Fast-Path ($|\Delta| \le 0.5\text{ km/h}$ while moving):** Bypasses numeric entry on the keypad bus and pulses Speed+/- directly on `X4` (if computed `pulses == 0`, falls through to full numeric entry so post-E-stop targets never short-circuit).
2. **Full Numeric Injection ($|\Delta| > 0.5\text{ km/h}$):** Enters nearest integer via `O2` + Enter, then trims fractional tenths via `X4` after reconnect and $150\text{ ms}$ settling (e.g., `12.6` = `O2` `13` + 4x Speed-).
3. **Incline (0.0–15.0%):** Whole percentages via `O2` Instant Incline; 0.1% fine steps via `X4` Incline+/-. Physical Quick Start homes incline to 0% ($\approx 49\text{ s}$ up / $\approx 48\text{ s}$ down full travel).

### 2.6 Physical `Speed +/-` & `Incline +/-` Dead Reckoning, Reconciliation & `[SpeedVerify]` (`ControlRuntime`)

Because T610 does not expose console target speed/incline over CSAFE, physical `Speed +/-` and `Incline +/-` button handling uses **Optimistic UI / Dead Reckoning + Closed-Loop Reconciliation**:

* **Immediate `Pressed` Step:** Short `Speed +/-` taps apply `±0.1 km/h` immediately on `Pressed` (rather than waiting for `Released`), guarded by `kSameButtonRefractoryMs = 80 ms` and chatter-burst detection (`kSpeedChatterGapMs = 100 ms`, `kSpeedBurstThreshold = 4` in `1.0 s`).
* **Calibrated Hold Dead Reckoning (`Holding`, `HoldCalibrationConfig`):** Persisted in NVS and live-updated via `GET / POST /api/v1/calibration/hold` (with a guided 3-step OLS wizard in `service.html` for all 4 directions: `speedUp`, `speedDown`, `inclineUp`, `inclineDown`). After `initialDelayMs`, `targetSpeedKmh` / `targetInclinePct` steps live every `repeatStepMs` (drift-free accumulation; `kMaxHoldDurationMs = 30 s`, `kSpeedSettlingTimeoutMs = 40 s`). Verified T610 defaults (all 4 buttons share the same ~`112–113 ms` internal console autorepeat clock): **Speed Up `1100 ms` / `112 ms`**, **Speed Down `1100 ms` / `113 ms`**, **Incline Up `1038 ms` / `112 ms`**, **Incline Down `1100 ms` / `113 ms`** ($\approx 0.89\text{ unit/s}$). Brief `< 220 ms` (`kHoldChatterResumeGapMs`) switch chatter dropouts mid-hold resume `Holding` seamlessly, and mid-hold buzzer beeps (`> 250 ms` after previous anchor via `ConsoleInterface::getBuzzerStartCount()`, gated against concurrent other-axis holds and outbound commands) apply one `±0.1` step and reset `initialDelayMs` to stay 1:1 with the console display.
* **Moving Linear Regression Reconciliation (`Settling` & `Idle`):** `SteadyStateDetector` runs an 8-point Moving Linear Regression at $5\text{ Hz}$ ($1.6\text{ s}$ window, immune to `SpeedSensor` low-pass autocorrelation). Steady state requires $|\text{slope}| \le 0.08\text{ km/h/s}$ and $\text{maxResidual} \le 0.25\text{ km/h}$ for $600\text{ ms}$ after `kSpeedSettlingDelayMs = 1100 ms`. Fine-tune taps during `Settling` apply an immediate `±0.1 km/h` step and extend `Settling`. An `Idle` safety net automatically reconciles physical adjustments (`!speedCommandTrustedForLearning`) if steady for $\ge 2.0\text{ s}$ and diverging by $\ge 0.35\text{ km/h}$. Physical `Incline +/-` holds reconcile to `InclineSensor` once motor motion stops (`Settling`).
* **Closed-Loop `[SpeedVerify]`:** After an automated outbound speed command completes, if the belt fails to respond within $2.5\text{ s}$ ($3.5\text{ s}$ on deceleration; $4.0\text{ s}$ when starting from $< 3.0\text{ km/h}$; `err > 0.8 km/h`, `progress < 0.3 km/h`), `ControlRuntime` resets the accepted speed baseline and retries once. Cancelled immediately on any physical `Speed +/-` press or tablet speed override.

---

## 3. Sensors & Calibration

### 3.1 Speed Sensor (`SpeedSensor`)

* **Signal:** Pin 7 ($11.4\text{ V}$ idle), $\approx 1.0\text{ Hz}$ at 1 km/h, $8.97\text{ Hz}$ at 10 km/h, $22.3\text{ Hz}$ at 25 km/h. Initial conversion: $\text{km/h} = \text{Hz} \times 1.1148 \times 1.02475$ (balanced 240 fps video calibration at `10` & `20 km/h`, $\pm 0.06\text{ km/h}$ across range; T610 `F00 = 101`).
* **Filtering:** `FALLING` ISR with `glitchRejectUs = 300` ($\mu\text{s}$), `pulseLockoutUs = 33000` ($\mu\text{s}$, $\approx 34.8\text{ km/h}$ physical ceiling), and `elapsed < refIntervalUs / 2` to reject T610 partner/bounce/mid-period noise edges. A 3-sample rolling median smooths display speed without affecting pulse-counted distance.
* **Thresholds & Staleness Guard:** Effective zero epsilon $0.01\text{ km/h}$; belt-moving threshold $0.5\text{ km/h}$. Age-decay starts at $\max(4T, 700\text{ ms})$ and marks `measurementValid = false` at $\max(6T, 1000\text{ ms})$ to prevent frozen-speed false steady states on sudden stops without dropping authority during Quick Start. Missing pulse timeout ($2\text{ s}$) forces speed to zero; `RUNNING` with no pulses for $> 2\text{ s}$ logs a mismatch fault.

### 3.2 Incline Sensor (`InclineSensor`)

* **Signal:** Pin 11 ($4.68\text{ V}$ idle, $\approx 394\text{ Hz}$ moving).
* **Filtering:** `CHANGE` ISR requiring both HIGH and LOW half-periods $\ge 200\ \mu\text{s}$ (with latched `lastLowValid`). Qualification: `movementStartWindowMs = 80 ms`, `movementStopTimeoutMs = 150 ms`. Failed 80 ms qualification bursts advance `baselineAcceptedPulseCount` so slow electrical noise cannot accumulate fake climb (verified `0 m` climb on 38 min flat run).
* **Calibration:** `pulsesPerPercentUp = 649.2f` (measured `0→15% = 9738` pulses), `pulsesPerPercentDown = 657.8f` (measured `15→0% = 9867` pulses).
* **Direction, Homing & Stationary IMU Fusion:** Physical `Up`/`Down` direction is derived independently from IMU deck angle delta ($\pm 0.18^\circ$ stationary, $\pm 0.35^\circ$ under vibration); stale command direction hints expire after $3.0\text{ s}$ stationary. `READY` auto-homing requires a level deck ($-3.5^\circ$ to $+1.5^\circ$) so power-cycles at non-zero incline cannot corrupt `zeroAngleDeg`. When stationary and calm ($\text{var} \le 0.02\text{ deg}^2$ for $1.5\text{ s}$), ZUPT IMU tilt fusion (`restorePosition`) recovers trusted incline if pulse trust is lost or drifts $\ge 1.2\%$.

### 3.3 IMU & Runner Presence (`ImuInterface`, `RunnerDynamics`)

* **Hardware:** Deck-mounted `LSM6DSOX` (I2C `0x6A`, `WHO_AM_I = 0x6C`) via `LTC4311` over shielded Cat6. Direct register readout (`0x1E`, `0x22..0x2D`) is used instead of FIFO. `begin()` retries up to 3x ($50\text{ ms}$ spacing).
* **Axis Mapping & Zero Reference:** `longitudinal = +X`, `lateral = +Z`, `vertical = +Y`. Deck angle: $\text{atan2}(-\text{longG}, \text{vertG})$. Flat-deck zero reference (`InclineConfig.imuZeroAngleDeg`, measured `-1.773°` on T610) is persisted in NVS, restored at boot, exported/restored in backups, and zeroed live via `POST /api/v1/commissioning/imu/zero` in `service.html`.
* **Runner Presence:** `RunnerDynamics` classifies `RunningOnBelt`, `OnSideRails`, and `NotPresent`. Uses a 15 Hz 1st-order low-pass filter (`lowPassCutoffHz = 15.0f`) against motor/roller noise, an activity-gated noise floor (freezes upward adaptation while `Active`/`Candidate`), and a **speed-dependent impact threshold** (`0.012 g` at $\le 3\text{ km/h}$ scaling linearly to `0.030 g` at $\ge 15\text{ km/h}$) to clear empty-belt roller vibration while preserving slow uphill walking detection. Other thresholds: `noiseMultiplier = 2.5`, `maximumStepIntervalMs = 2200 ms`, `activeRunnerTimeoutMs = 2600 ms`, `sideRailResumeTimeoutMs = 6000 ms`, `maximumActiveStepVariationPct = 35%`. When on side rails, FTMS/RSC speed is forced to zero and validated distance pauses.

### 3.4 Speed Calibration & Automatic Learning (`SpeedCalibration`)

* **Automatic Learning (`SpeedLearningTracker`):** Runs automatically with no manual approval step (transparent audit log in `service.html`). Tracks up to 10 dynamic speed points (`float` only, $\approx 432\text{ B}$ static RAM) using Welford's algorithm + 3-tap median pre-filter across $30\text{ s}$ stable windows ($\le 0.15\text{ km/h}$ peak-to-peak after $\ge 8\text{ s}$ settling).
* **Commit Gates (at session end, 3 s stop debounce):** RAM-only `isBeltStoppedCommitReady()` pre-check avoids 50 Hz NVS opens; atomic NVS read-modify-write runs only when candidates exist and the belt has been stationary for $3\text{ s}$. Requires confidence $\ge 75\%$ ($\ge 45\text{ s}$ steady, $\sigma \le 0.08\text{ km/h}$), cross-point interpolation consistency ($\pm 0.4\text{ km/h}$, slope $[0.75, 1.35]$), and immutable factory-ROM safety guardrail ($\pm 15\% / \pm 2.0\text{ km/h}$). Targets above the highest calibrated point extrapolate using the upper offset (clamped to `[0.8, maxSpeed]`) rather than clamping flat.
* **Pre-Fire Ramp Calibration (`RampCalibrationConfig`):** Measured 6-zone T610 defaults baked into firmware and persisted in NVS: `accelMsPerKmh = [2046, 1880, 1917]`, `decelMsPerKmh = [3350, 2355, 2753] ms/(km/h)` across zones `0.8–6`, `6–14`, `14–20 km/h` (`loadMultiplier = 1.15`). Used by `WorkoutSession::estimateSpeedRampMs()` for interval pre-fire timing.
* **External Commissioning:** PC-only (`service.html`). Authoritative for physical speed scaling and **maximum achievable speed** (e.g., if command `25.0` yields `24.8 km/h`, UI/API/FTMS cap selectable speed at `24.8 km/h`).

---

## 4. CSAFE, Safety Timings & Bluetooth

### 4.1 CSAFE Rules

* **Serial:** 9600 baud, 8-N-1. Poll every 200–250 ms; do not merge frames.
* **Frames:** Keep-alive `0xF1 0x85 0x85 0xF2`; Status `0xF1 0x80 0x80 0xF2`. Reset parser on `0xF1`, parse on `0xF2`. Full read-only probe across `0x90–0xBF` (in both `READY`, `PAUSED`, and `IN_USE`) confirmed T610 only implements a minimal CSAFE stub (`0x91 GETVERSION` returns hardcoded `01 02 03 04 05`, `0x92 GETID` returns `"00000"`; no speed, grade, time, or distance telemetry is exposed).

### 4.2 Safety & Timing Rules

* Incline motion timeout: $60\text{ s}$ | Startup sync suppression: $3.5\text{ s}$ | Resume debounce: $700\text{ ms}$
* CSAFE watchdog: $1500\text{ ms}$ | Ghost-running mismatch: $2\text{ s}$ | `STARTING` command expiry: $5\text{ s}$
* Quick Start belt startup delay: $\approx 4.5\text{ s}$ (`kQuickStartCountdownGuardMs`).
* **Emergency Stop (GPIO 18, active-low):** Suppresses double-stop counting, broadcasts `estopActive: true`, displays recovery modal, and re-issues current interval targets on physical restart.

### 4.3 Bluetooth FTMS, RSC & Auto-Incline (`BleManager`, `FtmsService`)

* **Stack & Connection Budget:** `NimBLE-Arduino @ 1.4.3` on Core 0 with `CONFIG_BT_NIMBLE_MAX_CONNECTIONS = 3` (1 Central HR + 2 Peripherals, e.g., Zwift + Watch) and `CONFIG_BT_NIMBLE_MAX_CCCDS = 16`. `BleManager` automatically restarts advertising when a peripheral connects while capacity remains (`occupied < 2`). `scan_->setMaxResults(0)` prevents scan-cache DRAM growth. `HeartRateClient` re-subscribes `0x2A37` CCCD (`0x2902`) on `onAuthenticationComplete` (`BLE_GAP_EVENT_ENC_CHANGE`) for Polar Verity Sense v3+ and recovers cleanly from transient `err=574` connect failures with 3 s retry.
* **Exposed GATT Services:**
  * **FTMS (`0x1826`):** `0x2ACD` Treadmill Data (`NOTIFY`, 4 Hz), `0x2ACC` Feature (`READ`, Target Setting bit 1 set), `0x2AD3` Training Status (`READ | NOTIFY`), `0x2AD4` Supported Speed Range (`READ`), `0x2AD5` Supported Inclination Range (`READ`: `0.0–15.0%`, `0.1%`), `0x2AD9` Control Point (`WRITE | INDICATE`), and `0x2ADA` Fitness Machine Status (`NOTIFY`: `0x01` Reset, `0x02` Stopped/Paused, `0x06` Target Inclination Changed on actual motor dispatch, `0xFF` Control Permission Lost).
  * **RSC (`0x1814`):** `0x2A53` Measurement (`NOTIFY`, 4 Hz), `0x2A54` Feature (`READ`), `0x2A5D` Sensor Location (`READ`).
  * **HR (`0x180D`):** `0x2A37` Heart Rate Measurement (`NOTIFY`, 1 Hz, re-broadcast from `HeartRateClient`).
* **Single-Owner Control & Manual-Mode Auto-Incline (`0x2AD9` → Core 1):**
  * Core 0 (`FtmsService`) tracks single-owner `controlOwnerHandle_` + `controlSessionId_` (incremented on new `0x00 Request Control`, `0x01 Reset`, or disconnect), enforces one outstanding procedure (`2.5 s` timeout), and exchanges fixed-size 4-deep FreeRTOS queues (`FtmsInclineRequest` / `FtmsControlResponse`) with Core 1 (`ControlRuntime`). All `indicate()` / `notify()` calls run outside `portENTER_CRITICAL`.
  * **Strict Gate (Core 1 authoritative):** Accepts `0x03 Set Target Inclination` only while `sessionActive && sessionState == Running && workoutId == kFreeRunWorkoutId`, no commissioning/fault active, and `!bleInclineOverridden` (else `0x05 Control Not Permitted`). Never drops incline on disconnect, reset, pause, or stop.
  * **Motor Protection:** Clamps `< 0.0% → 0.0%` and `> 15.0% → 15.0%` (replies `0x01 Success`); **`0.5%` deadband** vs. last actually dispatched motor target (`0.0%` return exception); **`2.0 s` motor cooldown** (persists across BLE reconnects); 1-slot latest-wins `pendingBleIncline_` revalidated before dispatch.
  * **Deterministic Override:** Physical T610 `InclinePlus`/`InclineMinus` events and local tablet `SetIncline`/`StepIncline` commands are processed *before* `pendingBleIncline_` in the same loop iteration, atomically setting `bleInclineOverridden = true`, clearing pending targets, and emitting `0x2ADA` `0xFF` (no auto-timeout; resume via `POST /api/v1/ble/incline-override`).
  * **KICKR RUN Name Toggle (`ble_kickr_run_name`):** Stored in NVS (default `false`, backward-compatible). When enabled, advertises `KICKR RUN` in scan response at boot (reboot required; configured in `service.html` → Backup → Bluetooth).
* **Units & FTMS Fields:** FTMS speed $0.01\text{ km/h}$, incline $0.1\%$ (always actual measured T610 incline, never last requested BLE target), session-relative Total Distance (Bit 2, $1\text{ m}$), Elevation Gain (Bit 4, $0.1\text{ m}$), Heart Rate (Bit 8), and Elapsed Time (Bit 10, $1\text{ s}$) — max 18-byte payload ($\le 20\text{ B}$ MTU). RSC speed $1/256\text{ m/s}$. Advertised max speed uses calibrated maximum achievable speed.
* **Data Sources:** Speed, cadence, walking/running state, and distance $\leftarrow$ `RunnerDynamics`; Incline/ramp angle $\leftarrow$ `InclineSensor`; Heart rate (only when valid) $\leftarrow$ `HeartRateClient`. Optional fields without an authoritative source are omitted.

---

## 5. Workout Lifecycle & Resume Policy

* **Passive Pause:** Stopping the belt (physical Stop, E-stop, or timeout) transitions `WorkoutSession` to `Suspended`, freezing elapsed time, validated distance, and step progress, and clearing active targets.
* **Seamless Physical Resume:** Because StrideControl cannot start the belt, pressing physical **Quick Start** on the console resumes belt motion. Once `SpeedSensor` confirms movement ($> 0.5\text{ km/h}$), `WorkoutSession` transitions `Suspended` $\rightarrow$ `Running` and re-issues the step's target incline and calibrated target speed (including after unintended E-stop or double Stop, via `resetAcceptedSpeedTarget()`). After E-stop/2x-Stop, `awaitingRestartSpeed` holds the step countdown cleanly (no UI flicker) until the belt reaches target speed and triggers the `3-2-1-KJØR!` overlay.
* **Interlocks & Anonymous FreeRun:** QuickStart is rejected if `isBeltMoving() == true`. Strictly driven by CSAFE `IN_USE` + first pulse (`startTrigger`), belt motion from `Idle`/`Completed` always starts a FreeRun — even before a user is selected (`activeUserId = 0`) so time and distance are never lost if a runner starts the belt on `s-user`. Selecting a user + `Manuell` binds to the running FreeRun seamlessly; stopping and choosing `Intervall` carries the elapsed manual time/profile into `manualSegment`. On `s-user`, `tablet.html` shows a live black `BÅNDET GÅR` status bar and locks `INTERVALL` (`Stopp båndet først`) while the belt is moving, and always returns cleanly to `s-user` if an ESP32 reboot is detected (via per-boot random `bootId` in `/api/v1/telemetry`).
* **User-Initiated Skip-to-Drag (`cancelramp`):** Tapping **Gå til drag** (`skiptodrag`) during `WARMUP`/`REST` sets `userSkipActive_ = true`, saves remaining step duration, and pre-fires the next `WORK` step. While `rampPreFireActive && rampCancelable`, **Avbryt** (`cancelramp`) restores the original step. Automatic pre-fire transitions are **not** cancelable.

---

## 6. Web Interfaces, API & Data Schemas

### 6.1 Web Interface Topology & Embedded Firmware Serving

All static Web-UI assets (`data/`, excluding `data/config/`) are deterministically gzipped at build time by `scripts/embed_webui.py` into gitignored `include/generated/webui_assets.h` (`PROGMEM`) and served directly from flash via `EmbeddedAssetResponse` (`1,436 B` stack copy buffer, `2,872 B` / 2 MSS in-flight cap, `Content-Encoding: gzip`, `ETag`/`304`, `Connection: close`). LittleFS is strictly reserved for persistent user data (history, settings, users, backups) and never shadows UI routes. `fw_build` is injected separately via `include/generated/fw_build.h` (`FwBuildInfo.cpp`) so every build updates `fw_build` without recompiling embedded assets.

| Route | File | Target | Purpose & Isolation |
| --- | --- | --- | --- |
| `/` | `index.html` | Phone / PC | Profile switching, visual/text interval builder, history charts, PNG export. **No links to service/simulator.** |
| `/tablet.html` | `tablet.html` | Console tablet | Live telemetry, 8+8 quick keys, interval coach, focus mode, BLE `AUTO` / `AUTO PAUSE` incline pill. **No links to service/simulator.** |
| `/service.html` | `service.html` | Desktop PC | Calibration, commissioning, diagnostics, maintenance, backup/restore, `KICKR RUN` BLE name toggle, ESP32 reboot. |
| `/simulator.html` | `simulator.html` | Testbench only | Virtual T610 stimulus (`STRIDECONTROL_TESTBENCH` only; `404` in production). |

* **Wi-Fi OTA v1 (`OtaManager`):** `POST /api/v1/ota/firmware` accepts raw `application/octet-stream` authenticated with `X-OTA-Token` from gitignored `include/secrets.h` (no open CORS). Validates the board target ID (`xiao-s3-testbench` vs. `devkitc1-t610`) at fixed offset `0x120` before touching flash (post-build checked by `scripts/verify_ota_bin.py`). Enforces `otaAllowed()` (belt stationary, no active session/commissioning, valid speed sensor when CSAFE offline), `otaMutex_` + atomic `otaInProgress_` coordinating all subsystems, 20 s inactivity timeout, `verifyRollbackLater()`, 120 s `esp_timer` hang guard, and 10 s health gate / 90 s rollback. Results persist in NVS `"sc_ota"` and surface in `GET /api/health`.
* **Activity Interlock & `#s-setup` (`tablet.html`):** Top bar dims to 20% and disables pointer events whenever belt speed $> 0.0\text{ km/h}$. `#s-setup` omits audio cues (fixed at `Kun drag`) and BLE name settings (moved to `service.html`). In manual mode, a compact pill next to `STIGNING` shows `AUTO` / `AUTO → X,X %` (green, tap pauses) or `AUTO PAUSE` (neutral gray, tap resumes), hidden whenever `ble_incline_state == "off"`.
* **Adaptive Telemetry Polling & Live Display (`tablet.html`):** Polls `/api/v1/telemetry` (serialized in PSRAM on ESP32) every `200 ms` while active, `120 ms` during physical `Speed`/`Incline` adjustment (`holding`/`settling`), `1000 ms` when idle, and `3000 ms` when hidden. Uses pure black `#000000` ink, dot decimals (`.`), sharp-black Garmin-style standstill display (`0:00 /km` or `0.0 km/t`; auto-`km/t` between `0.5` and `3.0 km/h`; `--` only when disconnected), and a `2.5 s` debounce on transient `authority=false` drops. Displays live dead-reckoned `targetSpeedKmh` / `targetInclinePct` during physical adjustments with `· Målt X.X` subtext. Countdown (`#r-cnt`) is role-colored in interval mode only.
* **Diagnostics Health (`/api/health`):** Exposes `free_heap`, `min_free_heap`, `max_alloc_heap`, per-task stack HWMs, `reset_reason`, and an `RTC_NOINIT_ATTR` `prev_boot` breadcrumb that survives panics/reboots.
* **Speed Prompt (Screen 5A):** Circular countdown depletes over the 15-second prompt window (`SPEED_PROMPT_DURATION_MS = 15000`), independent of remaining rest time.
* **Summary (Screen 9):** Posts session summary to `/api/v1/history` in the background (only if duration $\ge 2\text{ min}$, downsampled to $\approx 150$ points).
* **Tab Preservation (`index.html`):** Switching users preserves the History tab and reloads data; from the editor, mobile returns to the workout list while desktop selects the new user's most recent workout.

### 6.2 Control, Workout & History API Reference

Control endpoints enqueue into the bounded runtime queue and return `200 {"status":"queued"}` or `503` if unavailable/full.

| Method & Endpoint | Body / Params | Notes & Error Codes |
| --- | --- | --- |
| `GET /api/v1/telemetry` | — | Authoritative live telemetry snapshot (incl. `bootId`, `uiTag`, `lastPhysicalButton`, `ble_incline_state`, `ble_incline_target`). |
| `GET /api/health` | — | Heap (`free_heap`, `min_free_heap`, `max_alloc_heap`), task stack HWMs, `reset_reason`, `prev_boot` breadcrumb, and `ota` (`target_id`, `running_partition`, `img_state`, `allowed`, `last_result`, `max_write_ms`, `min_heap`, `fw_build`, `webui_hash`). |
| `POST /api/v1/ota/firmware` | Raw `.bin` (`X-OTA-Token`) | Wi-Fi OTA update (`application/octet-stream`); returns `401`/`400`/`409`/`503` on auth/target/safety/config errors. |
| `POST /api/v1/system/reboot` | — | Triggers controlled ESP32 reboot. |
| `GET / POST /api/v1/config/ble` | `bleStackEnabled`, `ble_kickr_run_name` | Read/save BLE stack enable and boot-time `KICKR RUN` advertised name (returns active `advertisedDeviceName`). |
| `POST /api/v1/ble/incline-override` | `{"override": <bool>}` | Explicitly pause (`true`) or resume (`false`) BLE auto-incline override in manual mode. |
| `GET / POST /api/v1/calibration/hold` | `HoldCalibrationConfig` JSON | Read/save per-direction hold-button autorepeat calibration (`speedUp`/`speedDown`/`inclineUp`/`inclineDown`) to NVS and update `ControlRuntime` live. |
| `GET /api/v1/calibration/ramp` | — | Read stored 6-zone `RampCalibrationConfig` (`accelMsPerKmh`, `decelMsPerKmh`, `calibrated`). |
| `POST /api/v1/commissioning/imu/zero` | — | Captures flat-deck (0%) IMU zero angle, persists `InclineConfig.imuZeroAngleDeg` to NVS (included in backup/restore), and zeroes live IMU. |
| `GET / POST /api/settings` | Full `SystemSettings` JSON | Atomic read/write (max 32 KB). Preserves `preferredHrMac`. |
| `POST /api/v1/control/quickstart` | — | Triggers QuickStart (aliased `/api/control/*`). |
| `POST /api/v1/control/stop` / `pause` / `resume` | — | Session state control. |
| `POST /api/v1/control/speed` | `{"speed": <kmh>}` or `{"delta": <kmh>}` | `400` if missing. |
| `POST /api/v1/control/incline` | `{"incline": <pct>}` or `{"delta": <pct>}` | `400` if missing. |
| `POST /api/v1/control/selectuser` | `{"userId": <u8>}` | Switches active user. |
| `POST /api/v1/control/mode` | `{"userId": <u8>, "isManual": <bool>}` | Manual vs. Interval mode. |
| `POST /api/v1/control/workout/select` | `{"userId": <u8>, "workoutId": <u16>}` | Bumps `lastUsedTimestamp = max + 1` and arms workout. |
| `POST /api/v1/control/workout/cutdrag` | — | Ends active `WORK` step early $\rightarrow$ next `REST`. |
| `POST /api/v1/control/workout/skiptodrag` | — | Skips `WARMUP`/`REST` $\rightarrow$ next `WORK` (`rampCancelable`). |
| `POST /api/v1/control/workout/cancelramp` | — | Cancels user `skiptodrag`. Returns `409` if not cancelable. |
| `POST /api/v1/control/workout/extendrest` | — | Adds +30 s to active `REST` step. |
| `POST /api/v1/control/workout/acceptspeedshift` / `rejectspeedshift` | — | Applies or rejects suggested work-speed delta for segment. |
| `POST /api/v1/control/workout/finalize` | — | Finalizes session and triggers summary. |
| `POST /api/v1/settings/workout` | `{"userId": <u8>, "workout": {...}}` | Create/update (max 4 KB). `409` if 16-workout limit reached. |
| `POST /api/v1/settings/workout/delete` | `{"userId": <u8>, "workoutId": <u16>}` | Atomic delete. `409` if session is `Running`. |
| `GET /api/v1/history?userId=<u8>` | Optional `&id=<entryId>` | Summary list (omits `laps`/`samples`) or full entry (`404` if missing). **Full backups must fetch each entry with `&id=<entryId>`.** |
| `POST /api/v1/history` | `{"userId": <u8>, "entry": {...}}` | Max **8192 B**, non-empty `entry.id` (deduplicated), retains **5 newest** by `startedAt` desc. `409` if `Running`. |

### 6.3 Settings, Workout & Text Editor Rules

* **Storage:** `/config/settings.json` (atomic `.tmp` + `.bak` + rename). Up to 4 users (`MAX_USERS`), 16 workouts/user, 16 segments/workout, 8 steps/group, 96 expanded steps max.
* **Defaults:** Speed quick keys `[6, 8, 10, 12, 14, 15, 16, 18]` km/h; incline quick keys `[0, 1, 2, 3, 4, 5, 6, 8]` %.
* **Sorting:** Monotonic `lastUsedTimestamp = max + 1` on save/select; sorted descending (top 2 shown as quick buttons on tablet).
* **Per-Step Progression:** `WorkoutStep` supports `speedProgressionPerRepKmh` on `WORK` steps ($-2.0$ to $+2.0\text{ km/h}$).
* **Text Editor (`index.html`):** Supports Norwegian/English step names (`Oppvarming`, `Drag`, `Hvile`, `Nedjogg`), durations (`20s`, `2min30s`, `1h`, `800m`, `1km`), speed (`4:20/km` or `13,8km/t`), incline (`2%`), and progression (`+0,1km/t`). A `4x` line starts a repeating group; a blank line closes it.

### 6.4 Visual Palette, Branding, Share Card & FIT Export

* **Unified Zone Palette (`index.html` & `tablet.html`):**
  * Warmup (`w`): `#FF9F0A` (orange, `--dw`)
  * Work / Drag (`d`): `#EF3340` (red, `--dd` / `--red`)
  * Rest / Pause / Transport (`r`): `#57C466` (green, `--dr`)
  * Cooldown (`c`) & manual speed curve/area: `#32ADE6` (blue, `--dc`)
  * Heart rate curve & marker (`■ Puls (bpm)`): `#FFFFFF`
* **Logo & Branding:** `/sportsmaster.png` (`1139×124 px`, `18.9 KB`) is used across `index.html` (mobile header with `filter: brightness(0)`, share card) and `tablet.html` (summary canvas). **`StrideControl` must never appear** on exported Strava cards or FIT metadata (always `Sportsmaster T610`).
* **Strava Share Card (`histImage()`, `1080×1350` PNG):**
  * Pure black `#000000` canvas with centered white `sportsmaster.png` logo (`480×52 px`) at bottom; no workout title/date/top logo.
  * Left speed axis starts at `0 km/t` (step `4`); right HR axis uses the same dynamic `20`-bpm scale as `renderHistDetail()` (`hrLo`–`hrHi`, `+26 bpm` headroom), distributed evenly from baseline to top gridline.
  * X-axis timestamps measure actual label widths (`≥ 24 px` gap) to prevent overlap; when a cooldown block exists, show its start timestamp and omit the end timestamp (keep the end timestamp on manual runs and workouts without cooldown).
  * Short intervals (`≥ 15` drags, single block) show a 3-column progression row aligned left (`64`), center (`540`), right (`1016`) with average speed and HR (`X bpm`, no `ca.` prefix).
  * Sharing uses Web Share API (`navigator.canShare({ files: [file] })` → `await navigator.share({ files: [file], title })`, ignoring `AbortError`) and falls back directly to `<a download>` + `URL.createObjectURL(blob)` (cleaned up via `URL.revokeObjectURL`) over HTTP / desktop.
* **FIT 2.0 Export (`histExportFit()`, `index.html`):** Self-contained 1 Hz binary `.fit` generator (`sportsmaster-t610-YYYY-MM-DD.fit`, `sport = 1`, `sub_sport = 1`) using runner-qualified speed (`q[4]`, `0 km/h` on side rails), half-open lap aggregation `[t0, t1)` (preventing cross-lap speed leakage), `grade` (`9`), `step_length` (`85`), `avg_step_length` (lap `120`, session `134`), `message_index` (`254`), `total_ascent` (`21`), `avg_grade` (`45`/`52`), `max_pos_grade` (`48`/`55`), `max_cadence` (`18`/`19`), `min_heart_rate` (`64`), `lap_trigger` (`1=time`, `2=distance`, `7=session_end`), `workout` (msg `26`), `device_info` (msg `23`, `product_name = "Sportsmaster T610"` + optional HR sensor), and official FIT invalid sentinels (`0xFF`/`0xFFFF`/`0x7FFF`) for missing sensors.
* **Backup Filenames (`service.html`):** Exported JSON backups are named `sportsmastert610-complete-backup-YYYY-MM-DD.json` (and matching `machine-calibration` / `users-backup` / `user-<id>` / `diagnostics` variants) and include `speed`, `incline` (with `imuZeroAngleDeg`), `ramp`, `hold`, `maintenance`, `ble`, and `users`.

---

## 7. TODO / Pending Physical Validation

* **Hardware Bench Check (`HARDWARE.md`):** Optional multimeter check of GPIO 18 (E-Stop voltage with key inserted vs. pulled, confirming `<= 3.3 V` long-term pin margin).
* **T610 `14.4%` E6 / Pulse Count Observation:** Physical keypad step to `15%` stopped with `E6` at `14.4%` once (cleared by power-cycle homing; subsequent `15.0%` test succeeded without `E6`). Monitor if running max incline.

> **Completed (2027-01-01):**
> * **Wi-Fi OTA v1 (`OtaManager`, `scripts/verify_ota_bin.py`, `d7ac2be`):** Fixed-offset `0x120` target ID verification before flash write, `X-OTA-Token` auth, `otaAllowed()` hard gates, `otaInProgress_` subsystem coordination, `verifyRollbackLater()`, 120 s `esp_timer` hang guard, 10 s health gate / 90 s rollback, and NVS `"sc_ota"` diagnostics. All 5 hardware tests passed on `esp32-s3-devkitc-1` (auth/target reject, normal OTA, mid-upload disconnect recovery, `setup()` panic rollback, and `loop()` hang 120 s rollback).
> * **Embedded Gzipped Web-UI (Phase 2, `scripts/embed_webui.py`, `FwBuildInfo`, `EmbeddedAssetResponse`, `6e6b811`):** Baked all 14 static assets (`361 KB` gzipped) into `PROGMEM` with deterministic gzip, `ETag`/`304`, separate `fw_build`, and a 2 MSS (`2,872 B`) in-flight streaming cap (`1,436 B` stack buffer) keeping `min_free_heap = 23.3–32.7 KB` under 1–8× bursts with `0.52 s` cold `/tablet.html`.
> * **BLE Dual Peripheral + FTMS Auto-Incline (Phase A & B):** Bumped `CONFIG_BT_NIMBLE_MAX_CCCDS=16`; added `0x2AD5`, `0x2AD9` (single-owner `controlOwnerHandle_` + `controlSessionId`, `2.5 s` procedure timeout, async 4-deep Core 0 ↔ Core 1 FreeRTOS queues), and `0x2ADA` (`0x01`/`0x02`/`0x06`/`0xFF`); implemented Core 1 FreeRun-only gating, `0.0–15.0%` clamp, `0.5%` deadband, `2.0 s` motor cooldown, 1-slot latest-wins queue, deterministic local-button/tablet override, `POST /api/v1/ble/incline-override`, boot-time `ble_kickr_run_name` toggle in `service.html`, minimalist `AUTO`/`AUTO PAUSE` pill in `tablet.html`, and removed `Lydvarsler`/`KICKR RUN` rows from `#s-setup`.

> **Completed (2026-12-31):**
> * **`[SpeedVerify]` Deceleration Margin, Anonymous CSAFE FreeRun & Reboot/Running-Belt `s-user` UX:** Added `3.5 s` `[SpeedVerify]` delay on deceleration (`ControlRuntime`), anonymous FreeRun start on CSAFE `IN_USE` + pulse from `Idle`/`Completed` (`WorkoutSession`), clean ESP32-reboot reset to `s-user` + live `BÅNDET GÅR` banner & locked `INTERVALL` (`Stopp båndet først`) in `tablet.html`, and fixed `HARDWARE.md` `O1` pin list (`7, 6, 41, 15, 8`).

> **Completed (2026-12-30):**
> * **Audit & Hardening (Runde 1–6):** Eliminated critical-section I/O in `HeartRateClient` and fixed `connect()`-failure `uint32_t` underflow (`err=574` `BleLifecycle` stall); added `scan_->setMaxResults(0)`; pre-initialized `X4` pins `HIGH` at start of `setup()`; fixed `WorkoutSession` Arrival Gate/pre-fire/`cancelRamp`/`skipToNextDrag`/`extendRest`/`cutDrag`/1x-Stop resume/E-Stop continuation window; eliminated 50 Hz NVS opens in `ControlRuntime`; fixed relay fast-path calibrated `currentValue`; moved `serveStatic` after API routes with internal-file filter; added PSRAM JSON allocator for `/api/v1/telemetry`; exported FTMS session distance, Elevation Gain (Bit 4), and Elapsed Time (Bit 10); fixed FIT export to use runner-qualified speed (`q[4]`).
> * **Speed-Dependent Impact Threshold (`RunnerDynamics`) & `SpeedCalibration` Extrapolation:** Implemented linear speed-dependent `minimumImpactThresholdG` (`0.012 g` at `<= 3 km/h` → `0.030 g` at `>= 15 km/h`) and upper-offset extrapolation in `SpeedCalibration::calculateCommand()` (`AboveCalibratedRange`).
> * **Full Physical T610 Commissioning:** Measured and persisted 6-zone ramp rates (`accel [2046, 1880, 1917]`, `decel [3350, 2355, 2753] ms/(km/h)`), persisted flat-deck IMU zero (`imuZeroAngleDeg = -1.773°`) in NVS + backup/restore, cleaned `service.html` (removed unused DeadTime/InclineRamp cards, added IMU zero button & dot/comma input support), and verified a 39-minute live workout (`23/23` first-try commands, `0` HR dropouts).

> **Completed (2026-12-29):**
> * **3-Step Hold-Button Autorepeat Calibration (`SettingsService`, `ControlRuntime`, `WebServerManager`, `service.html`):** Added NVS-persisted `HoldCalibrationConfig` (`GET/POST /api/v1/calibration/hold`) for `speedUp`, `speedDown`, `inclineUp`, `inclineDown` with live `ControlRuntime` updates and a guided display-based 3-step OLS calibration wizard in `service.html`. Empirically verified all 4 T610 axes share the same internal autorepeat clock: `speedUp 1100/112 ms`, `speedDown 1100/113 ms`, `inclineUp 1038/112 ms`, `inclineDown 1100/113 ms`.
> * **Physical `Speed +/-` Dead Reckoning & MLR Reconciliation (`ControlRuntime`, `tablet.html`):** Immediate `Pressed` `±0.1 km/h` step, calibrated dead-reckoning hold with `< 220 ms` (`kHoldChatterResumeGapMs`) dropout resume and `30 s` watchdog, 8-point Moving Linear Regression steady-state detector (`1.6 s` @ 5 Hz, `|slope| <= 0.08 km/h/s`), `Idle` safety-net reconciliation, `[SpeedVerify]` cancellation on physical press, `200 ms`/`120 ms` adaptive polling in `tablet.html`, and `RTC_NOINIT_ATTR` `prev_boot` + `max_alloc_heap` in `/api/health`.
> * **Live Workout Bug Fixes (`InclineSensor`, `WorkoutSession`, `TreadmillController`, `ConsoleInterface`, `tablet.html`):** Eliminated fake climb from noise bursts (`0 m` verified over 38 min flat run), fixed post-E-stop `resetAcceptedSpeedTarget()` + `awaitingRestartSpeed` countdown hold + `3-2-1-KJØR!` overlay, and colored interval countdown by step role.
> * **High-Speed Pulse Spike Fix (`SpeedSensor`):** Raised `pulseLockoutUs` from `2000 µs` to `33000 µs` (`~34.8 km/h` physical ceiling) and tightened dynamic lockout from `refIntervalUs / 4` to `refIntervalUs / 2`. Live physical test up to `25.0 km/h` verified `session.maxSpeedKmh = 25.50 km/h` (down from `49.04 km/h`), zero double-pulse spikes (`accepted=1782`, `rejectedLockout=1918`).

> **Completed (2026-12-27):**
> * **IMU vs. Physical Incline (`InclineVerifier`):** Physically validated on T610: `0.0%` (`-0.001°`), `5.0%` (`+3.084°` vs `2.862°`, `+0.221°`), `10.0%` (`+5.923°` vs `5.711°`, `+0.212°`), `14.4%` (`+8.408°` vs `8.194°`, `+0.214°`), and `15.0%` (`+8.565°` vs `8.531°`, `+0.034°`, no `E6`). `InclineVerifierConfig` thresholds (`0.35°` / `0.90°`) confirmed.
> * **Incline `POSITION_LIMIT_REACHED`, Level-Guarded `READY` Homing & Stationary IMU Fusion:** Expired stale `QuickStart` `DOWN` hints after `3.0 s` stationary, cleared direction on `confirmHomedAtZero()`, gated `READY` homing on level IMU angle (`-3.5°..+1.5°`), and added stationary ZUPT IMU tilt recovery (`1.5 s`, `var <= 0.02 deg²`). Verified live: `[InclineFusion]` auto-corrected `15.0% → 14.1%` at physical `14.0%`, and `15.0%` settled cleanly with `positionTrusted = true`.
