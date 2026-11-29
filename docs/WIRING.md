# Wiring & Hardware Setup Guide

This document details every connection required for the **Dual-Axis Solar Tracker & Automated Wiper** firmware in [`solar_tracker_wiper.ino`](../solar_tracker_wiper/solar_tracker_wiper.ino).

## 1. Complete Pin Mapping

| Arduino Uno Pin | Code Constant | Direction | Connected Component | Notes |
| --- | --- | --- | --- | --- |
| `A0` | `LDR_TL_PIN` | Input | Top-Left LDR divider / module | Quad LDR quadrant |
| `A1` | `LDR_TR_PIN` | Input | Top-Right LDR divider / module | Quad LDR quadrant |
| `A2` | `LDR_BL_PIN` | Input | Bottom-Left LDR divider / module | Quad LDR quadrant |
| `A3` | `LDR_BR_PIN` | Input | Bottom-Right LDR divider / module | Quad LDR quadrant |
| `A4` | `DUST_VO_PIN` | Input | Sharp GP2Y1010AU0F `Vo` (or Dust Pot in Wokwi) | Analog dust voltage |
| `A5` | `RAIN_AO_PIN` | Input | MH-RD Rain Sensor `AO` (or Rain Pot in Wokwi) | Analog rain voltage |
| `D2` | `STEPPER_DIR` | Output | A4988 `DIR` | `HIGH` = forward, `LOW` = reverse |
| `D3` | `STEPPER_STEP` | Output | A4988 `STEP` | 10 µs step pulse |
| `D4` | `STEPPER_EN` | Output | A4988 `ENABLE` | **Active LOW** (`LOW` = energized, `HIGH` = parked) |
| `D7` | `SWITCH_PIN` | Input (`INPUT_PULLUP`) | `ASW-07D-2` Master Toggle Switch (Wokwi mode) | Active `LOW` when closed to `GND` |
| `D8` | `SWITCH_LED` | Output | Switch Blue LED (Wokwi mode) | `HIGH` when system enabled (use 220 Ω–330 Ω resistor) |
| `D9` | `SERVO_X_PIN` | Output (PWM) | X-Axis Servo (Azimuth / Pan) | Signal wire |
| `D10` | `SERVO_Y_PIN` | Output (PWM) | Y-Axis Servo (Elevation / Tilt) | Signal wire |
| `D12` | `DUST_LED_PIN` | Output | Sharp GP2Y1010AU0F Pin 3 (`LED`) | **Active LOW** IR LED pulse |

---

## 2. LDR Quad Array (`A0`–`A3`)

Place the four LDRs in a 2×2 grid separated by an opaque cross-shaped divider so shadows fall cleanly across quadrants when the panel is misaligned:

```text
      +-----------+-----------+
      |  TL (A0)  |  TR (A1)  |
      +-----------+-----------+
      |  BL (A2)  |  BR (A3)  |
      +-----------+-----------+
```

### Option A: Bare 2-Pin LDRs (`LDR_INVERT_READING = false`)
Wire each LDR as a pull-down voltage divider (voltage **rises** in bright light):

```text
  5V ────[ LDR ]────┬────> Arduino Pin (A0–A3)
                    │
                 [ 10 kΩ ]
                    │
                   GND
```

### Option B: LDR / LM393 Modules or Wokwi LDRs (`LDR_INVERT_READING = true`)
Many 3-pin/4-pin LDR modules output a voltage that **drops** as brightness increases. Connect `VCC` → `5V`, `GND` → `GND`, `AO` → `A0`–`A3`, and set:
```cpp
#define LDR_INVERT_READING true
```

---

## 3. Sharp GP2Y1010AU0F Optical Dust Sensor (`A4`, `D12`)

The Sharp GP2Y1010AU0F uses a 6-pin connector and requires a small RC filter on its LED supply pin per the manufacturer datasheet:

| Sensor Pin | Function | Connection |
| --- | --- | --- |
| Pin 1 (`V-LED`) | IR LED supply | `5V` through a **150 Ω** resistor, with a **220 µF** capacitor to `GND` |
| Pin 2 (`LED-GND`) | IR LED ground | `GND` |
| Pin 3 (`LED`) | IR LED trigger (Active LOW) | Arduino **`D12`** |
| Pin 4 (`S-GND`) | Sensor ground | `GND` |
| Pin 5 (`Vo`) | Analog dust output | Arduino **`A4`** |
| Pin 6 (`Vcc`) | Sensor supply | `5V` |

> **Important:** The firmware pulses `D12` `LOW` for 280 µs before sampling `A4` and restores it `HIGH` 40 µs later (320 µs total pulse) every 250 ms.

---

## 4. MH-RD Rain Sensor (`A5`)

Connect the MH-RD control board to the Arduino:
- `VCC` → `5V`
- `GND` → `GND`
- `AO` → **`A5`** (`DO` is unused)

On the MH-RD module, `AO` reads near `~1023` when dry and **drops** below `500` (`REAL_RAIN_WET_LIMIT`) when water bridges the sensor plate.

---

## 5. NEMA 17 Stepper + A4988 Driver (`D2`, `D3`, `D4`)

Configure the A4988 in **Full-Step Mode** (`MS1`, `MS2`, `MS3` left unconnected / `LOW`), which matches `WIPER_SWEEP_STEPS = 100` (100 steps = 180° on a 1.8°/step NEMA 17).

| A4988 Pin | Connection |
| --- | --- |
| `DIR` | Arduino **`D2`** |
| `STEP` | Arduino **`D3`** |
| `ENABLE` | Arduino **`D4`** |
| `VDD` | Arduino `5V` |
| `GND` (logic) | Arduino `GND` |
| `RESET` & `SLEEP` | Bridged together (`RESET` ↔ `SLEEP`) |
| `VMOT` & `GND` (motor) | External **12V** power supply (+ **100 µF** decoupling capacitor across `VMOT` and `GND`) |
| `1A`, `1B`, `2A`, `2B` | NEMA 17 coil pairs |

> **Warning:** Adjust the A4988 current-limit potentiometer (`Vref`) to match your NEMA 17's rated current before connecting the motor, and **never** disconnect the stepper motor while `VMOT` is powered.

---

## 6. Dual-Axis Servos (`D9`, `D10`) & Power Distribution

- **X-Axis Servo (Azimuth / Pan):** Signal → **`D9`**
- **Y-Axis Servo (Elevation / Tilt):** Signal → **`D10`**

### Power Safety Notes
1. **Do not power both servos and the stepper from the Arduino's onboard 5V regulator.** Use a dedicated **5V / 2A–3A buck converter** (stepped down from the 12V battery) for the servos, and feed `12V` directly to the A4988 `VMOT` pin (and optionally via a switch to Arduino `VIN`).
2. **Breadboard Separation:** Keep sensors on a dedicated **5V sensor rail (breadboard 2)** and place the servos, master switch, A4988 driver, and NEMA 17 connections on **breadboard 1**.
3. **Common Ground:** Tie the `GND` of the 12V battery, 5V buck converter, A4988, servos, sensors, and Arduino together.
