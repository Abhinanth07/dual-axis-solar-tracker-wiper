# Bench Testing & Calibration Guide

Follow this sequence to validate each subsystem before running the complete mechanical assembly.

---

## Step 1: Bench-Test Solar Tracking Only

Before wiring the dust/rain sensors on `A4`/`A5`, disable wiper triggers so floating analog pins cannot accidentally fire the stepper:

```cpp
#define WOKWI_SIMULATION     false
#define ENABLE_WIPER_SENSORS false
```

1. Upload the sketch and open the Serial Monitor at **`115200` baud**.
2. Cover one LDR at a time and verify `LDR[TL:... TR:... BL:... BR:...]` behaves correctly:
   - Brighter light should give a **higher** number (`0` = dark, `1023` = brightest).
   - If the numbers go **down** in bright light, flip `LDR_INVERT_READING` to `true`.
3. Shine a flashlight across the LDR array:
   - Both servos start centered at `90°`, `90°` on boot.
   - Verify the X-axis tilts toward the brighter left/right side and the Y-axis tilts toward the brighter top/bottom side.
   - If an axis moves **away** from the light, swap `+=` and `-=` for that axis inside `updateSolarTracking()` in [`solar_tracker_wiper.ino`](../solar_tracker_wiper/solar_tracker_wiper.ino).

---

## Step 2: Tune Tracking Behavior

All tracking parameters are near the top of [`solar_tracker_wiper.ino`](../solar_tracker_wiper/solar_tracker_wiper.ino):

| Constant | Default | Purpose & How to Tune |
| --- | --- | --- |
| `SERVO_X_MIN` / `SERVO_X_MAX` | `5` / `175` | Mechanical soft stops (°) for azimuth. Narrow if the frame hits wires or stops. |
| `SERVO_Y_MIN` / `SERVO_Y_MAX` | `15` / `165` | Mechanical soft stops (°) for elevation. |
| `SERVO_STEP_DEG` | `1` | Degrees moved per update (kept small to avoid jerky snapping). |
| `LDR_TOLERANCE` | `22` | Deadband threshold. Increase if the servos jitter/hunt when facing steady light. |
| `FAST_ERR_THRESHOLD` | `140` | Difference above which the servos use `STEP_FAST_MS`. |
| `STEP_FAST_MS` / `STEP_SLOW_MS` | `10` / `25` | Step interval in ms (~100°/s fast slewing, ~40°/s fine lock-in). |
| `NIGHT_MIN_LIGHT` | `80` | Average LDR level below which tracking holds position (prevents night hunting). |

---

## Step 3: Calibrate Wiper & Contaminant Sensors

Once tracking is verified, wire `A4`, `A5`, `D12`, and the A4988 driver, then set:

```cpp
#define ENABLE_WIPER_SENSORS true
```

### Wiper Geometry & Speed
| Constant | Default | Purpose & How to Tune |
| --- | --- | --- |
| `WIPER_SWEEP_STEPS` | `100` | Number of full steps per single pass (`100` steps = 180° on a 1.8° NEMA 17). Adjust to match your panel width / rack travel. |
| `WIPER_CYCLES` | `2` | Number of back-and-forth sweeps per trigger. |
| `STEP_PULSE_INTERVAL_US` | `4000` | Microseconds between steps (4 ms/step). Increase for slower, higher-torque wiping. |
| `WIPER_END_PAUSE_MS` | `300` | Pause (ms) at each end before reversing direction. |
| `WIPER_COOLDOWN_MS` | `5000` | Minimum wait (ms) after parking before another wipe can start. |

With default settings (`2` cycles × (`2 × 100 × 4 ms` + `2 × 300 ms`)), one cleaning trigger takes **2.8 s**, and dust/rain sensors are polled every **250 ms**.

### Dust & Rain Thresholds
- **Physical Hardware (`WOKWI_SIMULATION = false`):**
  - `REAL_DUST_MG_M3_LIMIT = 0.25`: Triggers when Sharp GP2Y1010AU0F density $\ge 0.25\text{ mg/m}^3$ ($V_o \approx 2.06\text{ V}$, ~`422` ADC counts). Observe clean-air baseline in the Serial Monitor (`Dust:...`) and adjust above noise floor.
  - `REAL_RAIN_WET_LIMIT = 500`: Triggers when MH-RD `AO` drops $\le 500$. Place a few water droplets on the sensor plate and adjust if needed.
- **Wokwi Simulation (`WOKWI_SIMULATION = true`):**
  - `WOKWI_DUST_THRESHOLD = 600` (potentiometer on `A4`, triggers above `600`)
  - `WOKWI_RAIN_THRESHOLD = 600` (potentiometer on `A5`, triggers above `600`)
  - Toggle switch on `D7` (`INPUT_PULLUP`) must be closed (`LOW`) to enable the system; `D8` illuminates when active.

---

## Step 4: Outdoor Repeatability Check

After completing Wokwi simulation and indoor flashlight bench testing, validate the assembled system outdoors over several days while logging `115200`-baud Serial Monitor output (printed every `500 ms`) to confirm tracking stability and false-trigger immunity.
