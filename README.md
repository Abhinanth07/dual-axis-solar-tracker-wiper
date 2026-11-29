# Dual-Axis Solar Tracker & Automated Panel Wiper

[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
[![Platform](https://img.shields.io/badge/Platform-Arduino%20Uno-00979D.svg)](solar_tracker_wiper/solar_tracker_wiper.ino)

An Arduino Uno firmware project combining **adaptive dual-axis sun tracking** (4-LDR quad array + 2 servos) with an **automated, non-blocking surface cleaning wiper** (NEMA 17 stepper + A4988 driver) triggered by optical dust and rain sensors. Includes built-in **Wokwi simulation mode** so anyone can test or customize the logic before building physical hardware.

---

## Key Features

- **Adaptive Dual-Axis Sun Tracking (`D9`, `D10`):**
  - Reads a 2×2 quadrant LDR array (`A0`–`A3`) to compute azimuth (`X`) and elevation (`Y`) light differentials.
  - Moves strictly in `1°` steps with two speeds: fast slewing (`10 ms/step`) when far off-target (`|error| > 140`) and smooth lock-in (`25 ms/step`) near alignment.
  - Includes a deadband (`LDR_TOLERANCE = 22`), mechanical soft stops (`X: 5°–175°`, `Y: 15°–165°`), and darkness hold (`NIGHT_MIN_LIGHT = 80`) to prevent servo jitter and night hunting.
- **Automated Non-Blocking Wiper (`D2`–`D4`):**
  - State-machine control (`WIPER_IDLE` → `WIPER_SWEEP_FWD` → `WIPER_PAUSE_AT_END` → `WIPER_SWEEP_BACK` → `WIPER_PAUSE_AT_HOME`) pauses tracking while sweeping and de-energizes the A4988 driver (`ENABLE` `HIGH`) once parked.
  - Configurable sweep distance (`100` full steps = `180°` on a `1.8°` NEMA 17), cycle count (`2` back-and-forth sweeps), end pause (`300 ms`), and cooldown (`5000 ms`).
- **Dual Contaminant Sensing (`A4`, `A5`, `D12`):**
  - **Dust:** Sharp `GP2Y1010AU0F` optical dust sensor sampled via a non-stuttering `320 µs` IR LED pulse (`>= 0.25 mg/m³` trigger).
  - **Rain:** `MH-RD` rain sensor analog readout (`<= 500` wet trigger).
- **Wokwi Simulation & Bench-Test Flags:**
  - Switch seamlessly between physical sensors and Wokwi potentiometers/toggle switch using `#define` flags at the top of the sketch.
- **Live Serial Telemetry (`115200` baud):**
  - Streams LDR values, servo angles, dust/rain measurements, and wiper state every `500 ms`.

---

## System Architecture

```mermaid
flowchart LR
    LDR["4x LDR Array (A0-A3)"] --> MCU["Arduino Uno"]
    Dust["Sharp GP2Y1010AU0F Dust Sensor (A4, D12)"] --> MCU
    Rain["MH-RD Rain Sensor (A5)"] --> MCU
    Switch["Master Switch (D7, Wokwi mode)"] --> MCU

    MCU --> ServoX["X-Axis Azimuth Servo (D9)"]
    MCU --> ServoY["Y-Axis Elevation Servo (D10)"]
    MCU --> A4988["A4988 Driver (D2-D4) -> NEMA 17 Wiper"]
    MCU --> LED["Status LED (D8) & Serial Telemetry"]
```

---

## Hardware & Pin Mapping

| Component | Arduino Pin | Code Symbol | Notes |
| --- | --- | --- | --- |
| Top-Left LDR | `A0` | `LDR_TL_PIN` | Voltage divider or LDR module |
| Top-Right LDR | `A1` | `LDR_TR_PIN` | Voltage divider or LDR module |
| Bottom-Left LDR | `A2` | `LDR_BL_PIN` | Voltage divider or LDR module |
| Bottom-Right LDR | `A3` | `LDR_BR_PIN` | Voltage divider or LDR module |
| Dust Sensor `Vo` (or Wokwi Dust Pot) | `A4` | `DUST_VO_PIN` | Sharp `GP2Y1010AU0F` analog output |
| Rain Sensor `AO` (or Wokwi Rain Pot) | `A5` | `RAIN_AO_PIN` | `MH-RD` analog output |
| A4988 `DIR` | `D2` | `STEPPER_DIR` | Wiper motor direction |
| A4988 `STEP` | `D3` | `STEPPER_STEP` | Wiper step pulse (`4 ms/step`) |
| A4988 `ENABLE` | `D4` | `STEPPER_EN` | Active `LOW` (`HIGH` when parked) |
| Master Toggle Switch | `D7` | `SWITCH_PIN` | `INPUT_PULLUP` (used when `WOKWI_SIMULATION` is `true`) |
| Status LED | `D8` | `SWITCH_LED` | Active `HIGH` indicator (used in Wokwi mode) |
| X-Axis (Azimuth / Pan) Servo | `D9` | `SERVO_X_PIN` | `5°`–`175°` soft limits, boots at `90°` |
| Y-Axis (Elevation / Tilt) Servo | `D10` | `SERVO_Y_PIN` | `15°`–`165°` soft limits, boots at `90°` |
| Dust Sensor IR LED (`Pin 3`) | `D12` | `DUST_LED_PIN` | Active `LOW` (`320 µs` pulse) |

See [docs/WIRING.md](docs/WIRING.md) for schematics, Sharp dust sensor RC filter details (`150 Ω` + `220 µF`), A4988 full-step wiring, and power distribution guidelines.

---

## Getting Started

### 1. Clone the Repository
```bash
git clone https://github.com/<your-username>/dual-axis-solar-tracker-wiper.git
cd dual-axis-solar-tracker-wiper
```

### 2. Configure Build Flags
Open [`solar_tracker_wiper/solar_tracker_wiper.ino`](solar_tracker_wiper/solar_tracker_wiper.ino) and set the three flags at the top to match your setup:

```cpp
// true  = Wokwi simulation (potentiometers + simulated toggle switch)
// false = Physical hardware (Sharp GP2Y1010AU0F + MH-RD Rain + 12V switch)
#define WOKWI_SIMULATION     false

// true  = Wokwi LDR modules / LM393 LDR modules (voltage DROPS in bright light)
// false = Bare 2-pin LDRs wired 5V -> LDR -> Pin -> 10k -> GND (voltage RISES in light)
#define LDR_INVERT_READING   false

// Set to false while bench-testing flashlight tracking BEFORE wiring A4/A5
#define ENABLE_WIPER_SENSORS true
```

### 3. Build & Upload

#### Option A: Arduino IDE
1. Open `solar_tracker_wiper/solar_tracker_wiper.ino` in the **Arduino IDE**.
2. Select **Tools → Board → Arduino AVR Boards → Arduino Uno**.
3. Select the connected **Port** and click **Upload**.
4. Open **Tools → Serial Monitor** and set baud rate to **`115200`**.

*(Uses the built-in `Servo` library—no extra third-party libraries required.)*

#### Option B: PlatformIO
```bash
pio run -t upload
pio device monitor -b 115200
```

#### Option C: Wokwi Simulation
1. Set `#define WOKWI_SIMULATION true` (and `#define LDR_INVERT_READING true` if using Wokwi LDR modules).
2. Connect potentiometers to `A4` (Dust) and `A5` (Rain), a slide/toggle switch between `D7` and `GND`, an LED on `D8`, 4 LDRs on `A0`–`A3`, 2 servos on `D9`/`D10`, and an A4988 + stepper on `D2`–`D4`.
3. Flip the `D7` switch ON to start tracking and turn the `A4`/`A5` pots past `600` to trigger a wipe cycle.

---

## Serial Telemetry Format

At `115200` baud, the controller prints status lines every `500 ms`:

```text
=== Dual-Axis Solar Tracker & Automated Wiper Initialized ===
LDR[TL:512 TR:498 BL:505 BR:490] | Servo X:90° Y:90° | Dust:0.04 | Rain:980 | Wiper:IDLE
>>> WIPER ACTIVATED (DUST DETECTED) <<<
LDR[TL:510 TR:501 BL:503 BR:495] | Servo X:91° Y:90° | Dust:0.31 | Rain:978 | Wiper:WIPING
>>> WIPER PARKED — RESUMING SOLAR TRACKING <<<
```

---

## Repository Structure

```text
dual-axis-solar-tracker-wiper/
├── .github/
│   ├── ISSUE_TEMPLATE/
│   │   ├── bug_report.md
│   │   └── feature_request.md
│   └── workflows/
│       └── compile.yml          # GitHub Actions Arduino Uno compile check
├── docs/
│   ├── CALIBRATION.md           # Step-by-step bench testing & threshold tuning
│   └── WIRING.md                # Full pinout, schematics & power safety notes
├── solar_tracker_wiper/
│   └── solar_tracker_wiper.ino  # Main Arduino Uno firmware
├── .gitignore
├── CONTRIBUTING.md
├── LICENSE                      # MIT License
├── platformio.ini               # PlatformIO configuration
└── README.md
```

---

## Documentation

- **[Wiring & Hardware Setup](docs/WIRING.md)** — Pin assignments, LDR voltage divider vs. module setup, Sharp dust sensor RC circuit, A4988 wiring, and external power safety.
- **[Bench Testing & Calibration](docs/CALIBRATION.md)** — Step-by-step bring-up procedure, deadband/speed tuning, servo direction reversal, and dust/rain threshold calibration.

---

## Project Background & Credits

Originated as **ID1050A (2026) — Group 03**: *Automated Solar Panel Cleaning & Sun-Tracking System* (Anant Londhe, Anurag Parjapati, Aditya Shamra, Rithvik Tej Adirala, Abhinanth P, and Ashwin R).

> **Note:** Early project reports explored a single-axis servo + L298N brushed DC motor architecture. This repository implements the upgraded **dual-axis servo tracker + NEMA 17 / A4988 stepper wiper + Sharp dust / MH-RD rain sensor** firmware with Wokwi simulation support.

---

## License

This project is released under the [MIT License](LICENSE).
