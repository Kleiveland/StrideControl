# StrideControl

Older commercial treadmills like the Sportsmaster T610 and Runfit 99 are built to last, but their consoles feel dated. There is no Bluetooth, the displays are limited, and running structured intervals is awkward.

StrideControl is a low-cost, reversible DIY upgrade that solves this without permanently modifying the machine. You need to solder the interface hardware yourself, but installation inside the treadmill is non-invasive with no cut wires. The controller sits between the original buttons and the console, and hosts a web interface you open on a tablet or phone over Wi-Fi.

## What it does

- **Self-hosted tablet UI:** Control the treadmill from a browser on any tablet or phone (tested on a Lenovo Tab M10). No app or cloud service needed.
- **Custom quick keys:** Jump straight to your own speed and incline presets.
- **Interval workouts:** Build and run interval sessions, with workout history saved on the device.
- **Actual speed and incline:** Counts the treadmill's physical speed and incline pulses rather than relying only on the displayed target.
- **Bluetooth for Zwift:** Sends live speed and incline over Bluetooth FTMS and running pod (RSC) profiles. Two-way control from Zwift (FTMS Control Point) is planned.
- **Optional cadence and step-off detection:** An optional motion sensor tracks cadence and detects when you step onto the side rails while the belt keeps spinning.
- **Original panel stays intact:** The original buttons and the tablet work side by side.

## Hardware overview

- **Controller:** ESP32-S3-N16R8 (16 MB Flash, 8 MB PSRAM).
- **Display:** Any tablet or phone with a modern web browser.
- **Optional sensor:** Motion sensor for cadence and side-rail detection.

### Current prototype
The working prototype uses off-the-shelf analog switches (`4066`-series), optocouplers, logic level shifters, and an RS-232-to-TTL module for the treadmill's RJ45 CSAFE port. Because the `4066` switches depend on power/control signals to stay closed, full power-off pass-through is not yet guaranteed in this revision.

### Planned hardware revision (in progress)
The next revision moves to two small pass-through PCBs (a main controller board and a sensor tap board), built mostly with through-hole components for easier soldering:

- Deterministic buffers (`SN74LVC`/`SN74CBT` powered from the treadmill) and normally-closed PhotoMOS relays so the original buttons stay connected even when the ESP32 is powered off.
- `SP3232` RS-232 interface for the CSAFE port.
- Open PCB schematics and a full Mouser/LCSC parts list once the layout is locked down.

Wiring details, connector pinouts, and component notes are tracked in [HARDWARE.md](./Hardware.md).

## Compatibility

Built and tested on a **Sportsmaster T610** (DK City platform).

The **Runfit 99** was also sold under several other brand names that may share the same console and wiring:

- **DK City** Runfit 99
- **Eurosport Fitness** Runfit 99
- **HealthStream** Runfit 99
- **Magnum** Runfit 99
- **LA Fitness** Runfit 99

Compatibility with these rebranded versions has **not** been tested. Console revisions and regional models (120 V / 230 V) can differ, so check your connector pinouts and voltages before hooking anything up. If you test it on another model, feel free to open an issue or pull request.

## Documentation

- [DESIGN_GUIDE.md](./DESIGN_GUIDE.md): System architecture, protocol details, calibration, and API contracts.
- [HARDWARE.md](./Hardware.md): Wiring, connectors, current prototype notes, and planned two-board PCB design.
