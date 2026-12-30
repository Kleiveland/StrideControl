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
* Observation modules (`RunnerDynamics`, `InclineVerifier`, `FtmsService`) **never** issue control commands.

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
Services & UI (RscService, FtmsService, WebServerManager, LittleFS Web Apps)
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

* **Buzzer ACK & Closed-Loop Hold:** Requires a newer sequence with `event.startUs >= pressStartUs` and a single normal segment (`NORMAL_SINGLE`). `PHASE_A` buttons (`InstantIncline`, `1, 4, 5, 7, 8`) preload during `IDLE` from scan cycle #1 (`instantHoldMs = 90 ms`). `pressOwned()` releases once the buzzer ISR sees tone start (after ≥35 ms debounce) or caps at `holdMs + 60 ms` (≤180 ms, well below 500 ms repeat).
* **Retry Policy:** Only an unambiguous `NO_RESPONSE` permits one direct retry. `NORMAL_LONG` ($> 110\text{ ms}$), `MERGED_MULTI`, `DISTINCT_MULTI`, `EDGE_LOSS`, or `INVALID` trigger **CLR recovery**: stop sequence $\rightarrow$ send `CLR` once $\rightarrow$ verify `NORMAL_SINGLE` ($\approx 100.7\text{ ms}$) $\rightarrow$ restart full sequence. If CLR fails, abort and return `CLEAR_FAILED`. Never send `Enter` after an unverified sequence.

### 2.5 Command Execution Paths

1. **Side-Panel Fast-Path ($|\Delta| \le 0.5\text{ km/h}$ while moving):** Bypasses numeric entry on the keypad bus and pulses Speed+/- directly on `X4` (if computed `pulses == 0`, falls through to full numeric entry so post-E-stop targets never short-circuit).
2. **Full Numeric Injection ($|\Delta| > 0.5\text{ km/h}$):** Enters nearest integer via `O2` + Enter, then trims fractional tenths via `X4` after reconnect and $150\text{ ms}$ settling (e.g., `12.6` = `O2` `13` + 4x Speed-).
3. **Incline (0.0–15.0%):** Whole percentages via `O2` Instant Incline; 0.1% fine steps via `X4` Incline+/-. Physical Quick Start homes incline to 0% ($\approx 49\text{ s}$ up / $\approx 48\text{ s}$ down full travel).

### 2.6 Physical `Speed +/-` & `Incline +/-` Dead Reckoning, Reconciliation & `[SpeedVerify]` (`ControlRuntime`)

Because T610 does not expose console target speed/incline over CSAFE, physical `Speed +/-` and `Incline +/-` button handling uses **Optimistic UI / Dead Reckoning + Closed-Loop Reconciliation**:

* **Immediate `Pressed` Step:** Short `Speed +/-` taps apply `±0.1 km/h` immediately on `Pressed` (rather than waiting for `Released`), guarded by `kSameButtonRefractoryMs = 80 ms` and chatter-burst detection (`kSpeedChatterGapMs = 100 ms`, `kSpeedBurstThreshold = 4` in `1.0 s`).
* **Calibrated Hold Dead Reckoning (`Holding`, `HoldCalibrationConfig`):** Persisted in NVS and live-updated via `GET / POST /api/v1/calibration/hold` (with a guided 3-step OLS wizard in `service.html` for all 4 directions: `speedUp`, `speedDown`, `inclineUp`, `inclineDown`). After `initialDelayMs`, `targetSpeedKmh` / `targetInclinePct` steps live every `repeatStepMs` (drift-free accumulation; `kMaxHoldDurationMs = 30 s`, `kSpeedSettlingTimeoutMs = 40 s`). Verified T610 defaults (all 4 buttons share the same ~`112–113 ms` internal console autorepeat clock): **Speed Up `1100 ms` / `112 ms`**, **Speed Down `1100 ms` / `113 ms`**, **Incline Up `1038 ms` / `112 ms`**, **Incline Down `1100 ms` / `113 ms`** ($\approx 0.89\text{ unit/s}$). Brief `< 220 ms` (`kHoldChatterResumeGapMs`) switch chatter dropouts mid-hold resume `Holding` seamlessly, and mid-hold buzzer beeps (`> 250 ms` after previous anchor via `ConsoleInterface::getBuzzerStartCount()`, gated against concurrent other-axis holds and outbound commands) apply one `±0.1` step and reset `initialDelayMs` to stay 1:1 with the console display.
* **Moving Linear Regression Reconciliation (`Settling` & `Idle`):** `SteadyStateDetector` runs an 8-point Moving Linear Regression at $5\text{ Hz}$ ($1.6\text{ s}$ window, immune to `SpeedSensor` low-pass autocorrelation). Steady state requires $|\text{slope}| \le 0.08\text{ km/h/s}$ and $\text{maxResidual} \le 0.25\text{ km/h}$ for $600\text{ ms}$ after `kSpeedSettlingDelayMs = 1100 ms`. Fine-tune taps during `Settling` apply an immediate `±0.1 km/h` step and extend `Settling`. An `Idle` safety net automatically reconciles physical adjustments (`!speedCommandTrustedForLearning`) if steady for $\ge 2.0\text{ s}$ and diverging by $\ge 0.35\text{ km/h}$. Physical `Incline +/-` holds reconcile to `InclineSensor` once motor motion stops (`Settling`).
* **Closed-Loop `[SpeedVerify]`:** After an automated outbound speed command completes, if the belt fails to respond within $2.5\text{ s}$ (`err > 0.8 km/h`, `progress < 0.3 km/h`), `ControlRuntime` resets the accepted speed baseline and retries once. Cancelled immediately on any physical `Speed +/-` press or tablet speed override.

---

## 3. Sensors & Calibration

### 3.1 Speed Sensor (`SpeedSensor`)

* **Signal:** Pin 7 ($11.4\text{ V}$ idle), $\approx 1.0\text{ Hz}$ at 1 km/h, $8.97\text{ Hz}$ at 10 km/h, $22.3\text{ Hz}$ at 25 km/h. Initial conversion: $\text{km/h} = \text{Hz} \times 1.1148 \times 1.02475$ (balanced 240 fps video calibration at `10` & `20 km/h`, $\pm 0.06\text{ km/h}$ across range; T610 `F00 = 101`).
* **Filtering:** `FALLING` ISR with `glitchRejectUs = 300` ($\mu\text{s}$), `pulseLockoutUs = 33000` ($\mu\text{s}$, $\approx 34.8\text{ km/h}$ physical ceiling), and `elapsed < refIntervalUs / 2` to reject T610 partner/bounce/mid-period noise edges. A 3-sample rolling median smooths display speed without affecting pulse-counted distance.
* **Thresholds:** Effective zero epsilon $0.01\text{ km/h}$; belt-moving threshold $0.5\text{ km/h}$. Missing pulse timeout forces speed to zero; `RUNNING` with no pulses for $> 2\text{ s}$ logs a mismatch fault.

### 3.2 Incline Sensor (`InclineSensor`)

* **Signal:** Pin 11 ($4.68\text{ V}$ idle, $\approx 394\text{ Hz}$ moving).
* **Filtering:** `CHANGE` ISR requiring both HIGH and LOW half-periods $\ge 200\ \mu\text{s}$ (with latched `lastLowValid`). Qualification: `movementStartWindowMs = 80 ms`, `movementStopTimeoutMs = 150 ms`. Failed 80 ms qualification bursts advance `baselineAcceptedPulseCount` so slow electrical noise cannot accumulate fake climb (verified `0 m` climb on 38 min flat run).
* **Calibration:** `pulsesPerPercentUp = 649.2f` (measured `0→15% = 9738` pulses), `pulsesPerPercentDown = 657.8f` (measured `15→0% = 9867` pulses).
* **Direction, Homing & Stationary IMU Fusion:** Physical `Up`/`Down` direction is derived independently from IMU deck angle delta ($\pm 0.18^\circ$ stationary, $\pm 0.35^\circ$ under vibration); stale command direction hints expire after $3.0\text{ s}$ stationary. `READY` auto-homing requires a level deck ($-3.5^\circ$ to $+1.5^\circ$) so power-cycles at non-zero incline cannot corrupt `zeroAngleDeg`. When stationary and calm ($\text{var} \le 0.02\text{ deg}^2$ for $1.5\text{ s}$), ZUPT IMU tilt fusion (`restorePosition`) recovers trusted incline if pulse trust is lost or drifts $\ge 1.2\%$.

### 3.3 IMU & Runner Presence (`ImuInterface`, `RunnerDynamics`)

* **Hardware:** Deck-mounted `LSM6DSOX` (I2C `0x6A`, `WHO_AM_I = 0x6C`) via `LTC4311` over shielded Cat6. Direct register readout (`0x1E`, `0x22..0x2D`) is used instead of FIFO. `begin()` retries up to 3x ($50\text{ ms}$ spacing).
* **Axis Mapping:** `longitudinal = +X`, `lateral = +Z`, `vertical = +Y`. Deck angle: $\text{atan2}(-\text{longG}, \text{vertG})$.
* **Runner Presence:** `RunnerDynamics` classifies `RunningOnBelt`, `OnSideRails`, and `NotPresent`. Uses a 15 Hz 1st-order low-pass filter (`lowPassCutoffHz = 15.0f`) against motor/roller noise and an activity-gated noise floor (freezes upward adaptation while `Active`/`Candidate` so deck resonance cannot blind step detection at 16+ km/h). Tuned thresholds: `minimumImpactThresholdG = 0.012 g`, `noiseMultiplier = 2.5`, `maximumStepIntervalMs = 2200 ms`, `activeRunnerTimeoutMs = 2600 ms`, `sideRailResumeTimeoutMs = 6000 ms`, `maximumActiveStepVariationPct = 35%`. When on side rails, FTMS/RSC speed is forced to zero and validated distance pauses.

### 3.4 Speed Calibration & Automatic Learning (`SpeedCalibration`)

* **Automatic Learning (`SpeedLearningTracker`):** Runs automatically with no manual approval step (transparent audit log in `service.html`). Tracks up to 10 dynamic speed points (`float` only, $\approx 432\text{ B}$ static RAM) using Welford's algorithm + 3-tap median pre-filter across $30\text{ s}$ stable windows ($\le 0.15\text{ km/h}$ peak-to-peak after $\ge 8\text{ s}$ settling).
* **Commit Gates (at session end, 3 s stop debounce):** Confidence $\ge 75\%$ ($\ge 45\text{ s}$ steady, $\sigma \le 0.08\text{ km/h}$), cross-point interpolation consistency ($\pm 0.4\text{ km/h}$, slope $[0.75, 1.35]$), and immutable factory-ROM safety guardrail ($\pm 15\% / \pm 2.0\text{ km/h}$). Applied via confidence-adaptive EWMA; dirty flag prevents unnecessary NVS writes.
* **External Commissioning:** PC-only (`service.html`). Authoritative for physical speed scaling and **maximum achievable speed** (e.g., if command `25.0` yields `24.8 km/h`, UI/API/FTMS cap selectable speed at `24.8 km/h`).

---

## 4. CSAFE, Safety Timings & Bluetooth

### 4.1 CSAFE Rules

* **Serial:** 9600 baud, 8-N-1. Poll every 200–250 ms; do not merge frames.
* **Frames:** Keep-alive `0xF1 0x85 0x85 0xF2`; Status `0xF1 0x80 0x80 0xF2`. Reset parser on `0xF1`, parse on `0xF2`. Full read-only probe across `0x90–0xBF` (in both `READY`, `PAUSED`, and `IN_USE`) confirmed T610 only implements a minimal CSAFE stub (`0x91 GETVERSION` returns hardcoded `01 02 03 04 05`, `0x92 GETID` returns `"00000"`; no speed, grade, time, or distance telemetry is exposed).

### 4.2 Safety & Timing Rules

* Incline motion timeout: $60\text{ s}$ | Startup sync suppression: $3.5\text{ s}$ | Resume debounce: $700\text{ ms}$
* CSAFE watchdog: $1500\text{ ms}$ | Ghost-running mismatch: $2\text{ s}$ | `STARTING` command expiry: $5\text{ s}$
* Quick Start dead time: $\approx 4.5\text{ s}$ (pending automated `DeadTimeTracker` run).
* **Emergency Stop (GPIO 18, active-low):** Suppresses double-stop counting, broadcasts `estopActive: true`, displays recovery modal, and re-issues current interval targets on physical restart.

### 4.3 Bluetooth FTMS & RSC (`BleManager`)

* **Stack:** NimBLE-Arduino on Core 0 (dual-role HR central + FTMS/RSC peripheral servers, $4\text{ Hz}$ / $250\text{ ms}$ target cadence). `HeartRateClient` re-subscribes `0x2A37` CCCD (`0x2902`) on `onAuthenticationComplete` (`BLE_GAP_EVENT_ENC_CHANGE`) because Polar Verity Sense v3+ initiates SMP encryption ~1.5 s after connect and resets unencrypted subscriptions.
* **Units:** FTMS speed $0.01\text{ km/h}$, incline $0.1\%$; RSC speed $1/256\text{ m/s}$. Advertised max speed uses calibrated maximum achievable speed.
* **Data Sources:** Speed, cadence, walking/running state, and distance $\leftarrow$ `RunnerDynamics`; Incline/ramp angle $\leftarrow$ `InclineSensor`; Heart rate (only when valid) $\leftarrow$ `HeartRateClient`. Optional fields without an authoritative source are omitted.

---

## 5. Workout Lifecycle & Resume Policy

* **Passive Pause:** Stopping the belt (physical Stop, E-stop, or timeout) transitions `WorkoutSession` to `Suspended`, freezing elapsed time, validated distance, and step progress, and clearing active targets.
* **Seamless Physical Resume:** Because StrideControl cannot start the belt, pressing physical **Quick Start** on the console resumes belt motion. Once `SpeedSensor` confirms movement ($> 0.5\text{ km/h}$), `WorkoutSession` transitions `Suspended` $\rightarrow$ `Running` and re-issues the step's target incline and calibrated target speed (including after unintended E-stop or double Stop, via `resetAcceptedSpeedTarget()`). After E-stop/2x-Stop, `awaitingRestartSpeed` holds the step countdown cleanly (no UI flicker) until the belt reaches target speed and triggers the `3-2-1-KJØR!` overlay.
* **Interlocks:** QuickStart is rejected if `isBeltMoving() == true`. In manual mode, belt motion auto-starts a free-run session from `Idle`, `Completed`, or `Aborted`.
* **User-Initiated Skip-to-Drag (`cancelramp`):** Tapping **Gå til drag** (`skiptodrag`) during `WARMUP`/`REST` sets `userSkipActive_ = true`, saves remaining step duration, and pre-fires the next `WORK` step. While `rampPreFireActive && rampCancelable`, **Avbryt** (`cancelramp`) restores the original step. Automatic pre-fire transitions are **not** cancelable.

---

## 6. Web Interfaces, API & Data Schemas

### 6.1 Web Interface Topology

| Route | File | Target | Purpose & Isolation |
| --- | --- | --- | --- |
| `/` | `index.html` | Phone / PC | Profile switching, visual/text interval builder, history charts, PNG export. **No links to service/simulator.** |
| `/tablet.html` | `tablet.html` | Console tablet | Live telemetry, 8+8 quick keys, interval coach, focus mode. **No links to service/simulator.** |
| `/service.html` | `service.html` | Desktop PC | Calibration, commissioning, diagnostics, maintenance, backup/restore. |
| `/simulator.html` | `simulator.html` | Testbench only | Virtual T610 stimulus (`STRIDECONTROL_TESTBENCH` only). |

* **Activity Interlock (`tablet.html`):** Top bar dims to 20% and disables pointer events whenever belt speed $> 0.0\text{ km/h}$.
* **Adaptive Telemetry Polling & Live Display (`tablet.html`):** Polls `/api/v1/telemetry` every `200 ms` while active, `120 ms` during physical `Speed`/`Incline` adjustment (`holding`/`settling`), `1000 ms` when idle, and `3000 ms` when hidden. Displays live dead-reckoned `targetSpeedKmh` during physical adjustments with `· Målt X,X` subtext. Countdown (`#r-cnt`) is role-colored in interval mode only.
* **Diagnostics Health (`/api/health`):** Exposes `free_heap`, `min_free_heap`, `max_alloc_heap`, per-task stack HWMs, `reset_reason`, and an `RTC_NOINIT_ATTR` `prev_boot` breadcrumb that survives panics/reboots.
* **Speed Prompt (Screen 5A):** Circular countdown depletes over the 15-second prompt window (`SPEED_PROMPT_DURATION_MS = 15000`), independent of remaining rest time.
* **Summary (Screen 9):** Posts session summary to `/api/v1/history` in the background (only if duration $\ge 2\text{ min}$, downsampled to $\approx 150$ points).
* **Tab Preservation (`index.html`):** Switching users preserves the History tab and reloads data; from the editor, mobile returns to the workout list while desktop selects the new user's most recent workout.

### 6.2 Control, Workout & History API Reference

Control endpoints enqueue into the bounded runtime queue and return `200 {"status":"queued"}` or `503` if unavailable/full.

| Method & Endpoint | Body / Params | Notes & Error Codes |
| --- | --- | --- |
| `GET /api/v1/telemetry` | — | Authoritative live telemetry snapshot (incl. `lastPhysicalButton` for both `Pressed` and `Released` with `durationMs`). |
| `GET /api/health` | — | Heap (`free_heap`, `min_free_heap`, `max_alloc_heap`), task stack HWMs, `reset_reason`, and `RTC_NOINIT_ATTR` `prev_boot` breadcrumb. |
| `GET / POST /api/v1/calibration/hold` | `HoldCalibrationConfig` JSON | Read/save per-direction hold-button autorepeat calibration (`speedUp`/`speedDown`/`inclineUp`/`inclineDown`) to NVS and update `ControlRuntime` live. |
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
  * Dark flat `#0B0B0D` canvas with centered white `sportsmaster.png` logo (`480×52 px`) at bottom; no workout title/date/top logo.
  * Left speed axis starts at `0 km/t` (step `4`); right HR axis uses the same dynamic `20`-bpm scale as `renderHistDetail()` (`hrLo`–`hrHi`, `+26 bpm` headroom), distributed evenly from baseline to top gridline.
  * X-axis timestamps measure actual label widths (`≥ 24 px` gap) to prevent overlap; when a cooldown block exists, show its start timestamp and omit the end timestamp (keep the end timestamp on manual runs and workouts without cooldown).
  * Short intervals (`≥ 15` drags, single block) show a 3-column progression row aligned left (`64`), center (`540`), right (`1016`) with average speed and HR (`X bpm`, no `ca.` prefix).
  * Sharing uses Web Share API (`navigator.canShare({ files: [file] })` → `await navigator.share({ files: [file], title })`, ignoring `AbortError`) and falls back directly to `<a download>` + `URL.createObjectURL(blob)` (cleaned up via `URL.revokeObjectURL`) over HTTP / desktop.
* **FIT 2.0 Export (`histExportFit()`, `index.html`):** Self-contained 1 Hz binary `.fit` generator (`sportsmaster-t610-YYYY-MM-DD.fit`, `sport = 1`, `sub_sport = 1`) with half-open lap aggregation `[t0, t1)` (preventing cross-lap speed leakage), `grade` (`9`), `step_length` (`85`), `avg_step_length` (lap `120`, session `134`), `message_index` (`254`), `total_ascent` (`21`), `avg_grade` (`45`/`52`), `max_pos_grade` (`48`/`55`), `max_cadence` (`18`/`19`), `min_heart_rate` (`64`), `lap_trigger` (`1=time`, `2=distance`, `7=session_end`), `workout` (msg `26`), `device_info` (msg `23`, `product_name = "Sportsmaster T610"` + optional HR sensor), and official FIT invalid sentinels (`0xFF`/`0xFFFF`/`0x7FFF`) for missing sensors.

---

## 7. TODO / Pending Physical Validation

* **Speed-Dependent Impact Threshold (`RunnerDynamics`):** Empty-belt sweep (2026-12-30, `F00 = 101`) measured `noiseFloorG` / `maxPk` across speeds: `2 km/t` (`0.00124 / 0.01440 g`), `4 km/t` (`0.00173 / 0.01440 g`), `6.24 km/t` (`0.00201 / 0.01467 g`, **false `ACTIVE`**), `10.22 km/t` (`0.00206 / 0.01454 g`), `15.26 km/t` (`0.00522 / 0.01929 g`, **32 false impacts/8 s**), `18.28 km/t` (`0.00404 / 0.01892 g`). Implement linear speed-dependent `minimumImpactThresholdG`: `0.012 g` at `<= 3 km/h` → `0.030 g` at `>= 15 km/h` (keeps slow uphill walk detection at `1.92 km/h` while clearing empty-belt roller peaks with ~1.55× margin).
* **`SpeedCalibration` `AboveCalibratedRange` Clamping Fix:** An auto-learned 2-point table (`4.23 → 4.20`, `10.29 → 10.25`, `commandMapValid = true`) clamped all higher targets (e.g. `15.0` → `10.2 km/t`) in `SpeedCalibration::calculateCommand()` (`AboveCalibratedRange`). Change extrapolation above the highest calibrated point to apply the upper offset / 1:1 identity (clamped to `[0.8, 25.0]`) instead of holding at the highest table command.
* **T610 `14.4%` E6 / Pulse Count Observation:** Physical keypad step to `15%` stopped with `E6` at `14.4%` (cleared by power-cycle homing). Also observed `movementPulseCount = 3449 / 3273 / 3056` across `0→5→10→14.4%` with high `rejectedPulseCount` while belt was `IN_USE`.

> **Completed (2026-12-29):**
> * **3-Step Hold-Button Autorepeat Calibration (`SettingsService`, `ControlRuntime`, `WebServerManager`, `service.html`):** Added NVS-persisted `HoldCalibrationConfig` (`GET/POST /api/v1/calibration/hold`) for `speedUp`, `speedDown`, `inclineUp`, `inclineDown` with live `ControlRuntime` updates and a guided display-based 3-step OLS calibration wizard in `service.html`. Empirically verified all 4 T610 axes share the same internal autorepeat clock: `speedUp 1100/112 ms`, `speedDown 1100/113 ms`, `inclineUp 1038/112 ms`, `inclineDown 1100/113 ms`.
> * **Physical `Speed +/-` Dead Reckoning & MLR Reconciliation (`ControlRuntime`, `tablet.html`):** Immediate `Pressed` `±0.1 km/h` step, calibrated dead-reckoning hold with `< 220 ms` (`kHoldChatterResumeGapMs`) dropout resume and `30 s` watchdog, 8-point Moving Linear Regression steady-state detector (`1.6 s` @ 5 Hz, `|slope| <= 0.08 km/h/s`), `Idle` safety-net reconciliation, `[SpeedVerify]` cancellation on physical press, `200 ms`/`120 ms` adaptive polling in `tablet.html`, and `RTC_NOINIT_ATTR` `prev_boot` + `max_alloc_heap` in `/api/health`.
> * **Live Workout Bug Fixes (`InclineSensor`, `WorkoutSession`, `TreadmillController`, `ConsoleInterface`, `tablet.html`):** Eliminated fake climb from noise bursts (`0 m` verified over 38 min flat run), fixed post-E-stop `resetAcceptedSpeedTarget()` + `awaitingRestartSpeed` countdown hold + `3-2-1-KJØR!` overlay, and colored interval countdown by step role.
> * **High-Speed Pulse Spike Fix (`SpeedSensor`):** Raised `pulseLockoutUs` from `2000 µs` to `33000 µs` (`~34.8 km/h` physical ceiling) and tightened dynamic lockout from `refIntervalUs / 4` to `refIntervalUs / 2`. Live physical test up to `25.0 km/h` verified `session.maxSpeedKmh = 25.50 km/h` (down from `49.04 km/h`), zero double-pulse spikes (`accepted=1782`, `rejectedLockout=1918`).

> **Completed (2026-12-27):**
> * **IMU vs. Physical Incline (`InclineVerifier`):** Physically validated on T610: `0.0%` (`-0.001°`), `5.0%` (`+3.084°` vs `2.862°`, `+0.221°`), `10.0%` (`+5.923°` vs `5.711°`, `+0.212°`), `14.4%` (`+8.408°` vs `8.194°`, `+0.214°`), and `15.0%` (`+8.565°` vs `8.531°`, `+0.034°`, no `E6`). `InclineVerifierConfig` thresholds (`0.35°` / `0.90°`) confirmed.
> * **Incline `POSITION_LIMIT_REACHED`, Level-Guarded `READY` Homing & Stationary IMU Fusion:** Expired stale `QuickStart` `DOWN` hints after `3.0 s` stationary, cleared direction on `confirmHomedAtZero()`, gated `READY` homing on level IMU angle (`-3.5°..+1.5°`), and added stationary ZUPT IMU tilt recovery (`1.5 s`, `var <= 0.02 deg²`). Verified live: `[InclineFusion]` auto-corrected `15.0% → 14.1%` at physical `14.0%`, and `15.0%` settled cleanly with `positionTrusted = true`.
