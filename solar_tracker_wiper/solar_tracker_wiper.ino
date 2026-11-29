#include <Servo.h>

// =========================================================================
// QUICK CONFIGURATION FLAGS
// =========================================================================
// true  = Wokwi simulation (potentiometers + simulated toggle switch)
// false = Physical hardware (Sharp GP2Y1010AU0F + MH-RD Rain + 12V switch)
#define WOKWI_SIMULATION     false

// true  = Wokwi LDR modules / LM393 LDR modules (voltage DROPS in bright light)
// false = Bare 2-pin LDRs wired 5V -> LDR -> Pin -> 10k -> GND (voltage RISES in light)
#define LDR_INVERT_READING   false

// Set to false while bench-testing flashlight tracking BEFORE wiring A4/A5
#define ENABLE_WIPER_SENSORS true

// =========================================================================
// PIN DEFINITIONS
// =========================================================================
const uint8_t LDR_TL_PIN    = A0;  // Top-Left LDR
const uint8_t LDR_TR_PIN    = A1;  // Top-Right LDR
const uint8_t LDR_BL_PIN    = A2;  // Bottom-Left LDR
const uint8_t LDR_BR_PIN    = A3;  // Bottom-Right LDR
const uint8_t DUST_VO_PIN   = A4;  // Sharp GP2Y1010AU0F Vo (Wokwi: Dust Pot)
const uint8_t RAIN_AO_PIN   = A5;  // MH-RD Rain Sensor AO (Wokwi: Rain Pot)

const uint8_t STEPPER_DIR   = 2;   // A4988 DIR
const uint8_t STEPPER_STEP  = 3;   // A4988 STEP
const uint8_t STEPPER_EN    = 4;   // A4988 ENABLE (Active LOW)
const uint8_t SWITCH_PIN    = 7;   // Simulated ASW-07D-2 Master Switch
const uint8_t SWITCH_LED    = 8;   // Simulated ASW-07D-2 Blue LED
const uint8_t SERVO_X_PIN   = 9;   // X-Axis (Azimuth / Pan) Servo
const uint8_t SERVO_Y_PIN   = 10;  // Y-Axis (Elevation / Tilt) Servo
const uint8_t DUST_LED_PIN  = 12;  // Sharp GP2Y1010AU0F Pin 3 (IR LED, Active LOW)

// =========================================================================
// ADAPTIVE STEP-WISE SOLAR TRACKING PARAMETERS
// =========================================================================
const int SERVO_X_MIN         = 5;    // Mechanical soft stops (degrees)
const int SERVO_X_MAX         = 175;
const int SERVO_Y_MIN         = 15;
const int SERVO_Y_MAX         = 165;
const int SERVO_STEP_DEG      = 1;    // Strictly 1° per step (never snaps 0->180)

const int LDR_TOLERANCE       = 22;   // Deadband to stop jitter when aligned
const int FAST_ERR_THRESHOLD  = 140;  // Light error above this uses fast stepping
const unsigned long STEP_FAST_MS = 10; // ~100°/sec to follow fast flashlight sweeps
const unsigned long STEP_SLOW_MS = 25; // ~40°/sec for smooth final lock-in
const int NIGHT_MIN_LIGHT     = 80;   // Hold position in darkness (0..1023)

// =========================================================================
// WIPER & CONTAMINANT PARAMETERS (NEMA 17 + A4988, Full-Step Mode)
// =========================================================================
const int WIPER_SWEEP_STEPS   = 100;  // 100 full steps = 180° on 1.8° NEMA 17
const int WIPER_CYCLES        = 2;    // Back-and-forth sweeps per trigger
const unsigned long STEP_PULSE_INTERVAL_US = 4000; // Wiper speed (4 ms/step)
const unsigned long WIPER_END_PAUSE_MS     = 300;  // Pause at each end of sweep
const unsigned long WIPER_COOLDOWN_MS      = 5000; // Cooldown between wipes (ms)

// Trigger Thresholds
const int   WOKWI_DUST_THRESHOLD  = 600;   // Wokwi pot > 600 triggers wipe
const int   WOKWI_RAIN_THRESHOLD  = 600;   // Wokwi pot > 600 triggers wipe
const float REAL_DUST_MG_M3_LIMIT = 0.25;  // Sharp GP2Y1010AU0F limit (mg/m^3)
const int   REAL_RAIN_WET_LIMIT   = 500;   // MH-RD AO drops below 500 when wet

// =========================================================================
// OBJECTS & STATE VARIABLES
// =========================================================================
Servo servoX;
Servo servoY;

int posX = 90;
int posY = 90;

unsigned long lastServoStepMs   = 0;
unsigned long lastSensorCheckMs = 0;
unsigned long lastTelemetryMs   = 0;
unsigned long lastWipeFinishMs  = 0;

// Non-blocking Wiper State Machine
enum WiperState {
  WIPER_IDLE,
  WIPER_SWEEP_FWD,
  WIPER_PAUSE_AT_END,
  WIPER_SWEEP_BACK,
  WIPER_PAUSE_AT_HOME
};

WiperState wiperState      = WIPER_IDLE;
int wiperStepCount         = 0;
int wiperCycleCount        = 0;
unsigned long lastStepUs   = 0;
unsigned long wiperPauseMs = 0;

// Cached sensor readings for Serial Monitor telemetry
int ldrTL = 0, ldrTR = 0, ldrBL = 0, ldrBR = 0;
float dustReading = 0.0;
int rainReading   = 0;
bool dustAlert    = false;
bool rainAlert    = false;

// -------------------------------------------------------------------------
// Helper: Read LDR Brightness (0 = Pitch Dark, 1023 = Brightest Light)
// -------------------------------------------------------------------------
int readLightLevel(uint8_t pin) {
  int raw = (analogRead(pin) + analogRead(pin)) / 2;
#if LDR_INVERT_READING
  return 1023 - raw;
#else
  return raw;
#endif
}

// -------------------------------------------------------------------------
// Helper: Non-Stuttering Dust Sensor Read
// -------------------------------------------------------------------------
float readDustSensor() {
#if WOKWI_SIMULATION
  return (float)analogRead(DUST_VO_PIN);
#else
  // 320 us active-LOW IR LED pulse; the 250 ms checkContaminants() interval
  // already guarantees >10 ms between LED pulses without blocking servo motion.
  digitalWrite(DUST_LED_PIN, LOW);
  delayMicroseconds(280);
  int rawVo = analogRead(DUST_VO_PIN);
  delayMicroseconds(40);
  digitalWrite(DUST_LED_PIN, HIGH);

  float voltage = rawVo * (5.0 / 1024.0);
  float dustDensity = (0.17 * voltage) - 0.1; // mg/m^3
  return (dustDensity < 0.0) ? 0.0 : dustDensity;
#endif
}

// -------------------------------------------------------------------------
// Continuous Adaptive Step-Wise Solar Tracking
// -------------------------------------------------------------------------
void updateSolarTracking(unsigned long nowMs) {
  if (nowMs - lastServoStepMs < STEP_FAST_MS) return;

  ldrTL = readLightLevel(LDR_TL_PIN);
  ldrTR = readLightLevel(LDR_TR_PIN);
  ldrBL = readLightLevel(LDR_BL_PIN);
  ldrBR = readLightLevel(LDR_BR_PIN);

  int avgAll = (ldrTL + ldrTR + ldrBL + ldrBR) / 4;
  if (avgAll < NIGHT_MIN_LIGHT) {
    lastServoStepMs = nowMs;
    return; // Hold position in darkness to avoid hunting
  }

  int diffX = ((ldrTL + ldrBL) / 2) - ((ldrTR + ldrBR) / 2); // + => brighter Left
  int diffY = ((ldrTL + ldrTR) / 2) - ((ldrBL + ldrBR) / 2); // + => brighter Top

  // Fast stepping when far off-target; slower stepping near center to avoid overshoot
  int absX = abs(diffX);
  int absY = abs(diffY);
  int maxErr = (absX > absY) ? absX : absY;
  unsigned long stepInterval = (maxErr > FAST_ERR_THRESHOLD) ? STEP_FAST_MS : STEP_SLOW_MS;

  if (nowMs - lastServoStepMs < stepInterval) return;
  lastServoStepMs = nowMs;

  bool moved = false;

  // X-Axis (Azimuth): swap += and -= if your servo rotates away from the light
  if (diffX > LDR_TOLERANCE && posX < SERVO_X_MAX) {
    posX += SERVO_STEP_DEG;
    moved = true;
  } else if (diffX < -LDR_TOLERANCE && posX > SERVO_X_MIN) {
    posX -= SERVO_STEP_DEG;
    moved = true;
  }

  // Y-Axis (Elevation): swap += and -= if your servo tilts away from the light
  if (diffY > LDR_TOLERANCE && posY < SERVO_Y_MAX) {
    posY += SERVO_STEP_DEG;
    moved = true;
  } else if (diffY < -LDR_TOLERANCE && posY > SERVO_Y_MIN) {
    posY -= SERVO_STEP_DEG;
    moved = true;
  }

  if (moved) {
    servoX.write(posX);
    servoY.write(posY);
  }
}

// -------------------------------------------------------------------------
// Issue a Single Step Pulse to the A4988 Driver
// -------------------------------------------------------------------------
void pulseStepperOnce() {
  digitalWrite(STEPPER_STEP, HIGH);
  delayMicroseconds(10);
  digitalWrite(STEPPER_STEP, LOW);
}

// -------------------------------------------------------------------------
// Non-Blocking Wiper State Machine
// -------------------------------------------------------------------------
void startWiperCycle(const char* reason) {
  Serial.print(F(">>> WIPER ACTIVATED ("));
  Serial.print(reason);
  Serial.println(F(") <<<"));

  digitalWrite(STEPPER_EN, LOW);   // Enable A4988 driver
  digitalWrite(STEPPER_DIR, HIGH); // Sweep forward (CW)
  wiperStepCount  = 0;
  wiperCycleCount = 0;
  wiperState      = WIPER_SWEEP_FWD;
  lastStepUs      = micros();
}

void updateWiper(unsigned long nowMs) {
  if (wiperState == WIPER_IDLE) return;

  unsigned long nowUs = micros();

  switch (wiperState) {
    case WIPER_SWEEP_FWD:
      if (nowUs - lastStepUs >= STEP_PULSE_INTERVAL_US) {
        lastStepUs = nowUs;
        pulseStepperOnce();
        wiperStepCount++;
        if (wiperStepCount >= WIPER_SWEEP_STEPS) {
          wiperPauseMs = nowMs;
          wiperState   = WIPER_PAUSE_AT_END;
        }
      }
      break;

    case WIPER_PAUSE_AT_END:
      if (nowMs - wiperPauseMs >= WIPER_END_PAUSE_MS) {
        digitalWrite(STEPPER_DIR, LOW); // Reverse back to home (CCW)
        wiperStepCount = 0;
        wiperState     = WIPER_SWEEP_BACK;
        lastStepUs     = micros();
      }
      break;

    case WIPER_SWEEP_BACK:
      if (nowUs - lastStepUs >= STEP_PULSE_INTERVAL_US) {
        lastStepUs = nowUs;
        pulseStepperOnce();
        wiperStepCount++;
        if (wiperStepCount >= WIPER_SWEEP_STEPS) {
          wiperCycleCount++;
          wiperPauseMs = nowMs;
          wiperState   = WIPER_PAUSE_AT_HOME;
        }
      }
      break;

    case WIPER_PAUSE_AT_HOME:
      if (nowMs - wiperPauseMs >= WIPER_END_PAUSE_MS) {
        if (wiperCycleCount < WIPER_CYCLES) {
          digitalWrite(STEPPER_DIR, HIGH); // Start next sweep forward
          wiperStepCount = 0;
          wiperState     = WIPER_SWEEP_FWD;
          lastStepUs     = micros();
        } else {
          digitalWrite(STEPPER_EN, HIGH);  // Park and de-energize stepper
          wiperState       = WIPER_IDLE;
          lastWipeFinishMs = nowMs;
          Serial.println(F(">>> WIPER PARKED — RESUMING SOLAR TRACKING <<<"));
        }
      }
      break;

    default:
      break;
  }
}

// -------------------------------------------------------------------------
// Check Dust & Rain Sensors
// -------------------------------------------------------------------------
void checkContaminants(unsigned long nowMs) {
#if !ENABLE_WIPER_SENSORS
  return;
#endif

  if (nowMs - lastSensorCheckMs < 250) return;
  lastSensorCheckMs = nowMs;

  dustReading = readDustSensor();
  rainReading = analogRead(RAIN_AO_PIN);

#if WOKWI_SIMULATION
  dustAlert = (dustReading >= WOKWI_DUST_THRESHOLD);
  rainAlert = (rainReading >= WOKWI_RAIN_THRESHOLD);
#else
  dustAlert = (dustReading >= REAL_DUST_MG_M3_LIMIT);
  rainAlert = (rainReading <= REAL_RAIN_WET_LIMIT);
#endif

  bool cooldownDone = (lastWipeFinishMs == 0) ||
                      (nowMs - lastWipeFinishMs >= WIPER_COOLDOWN_MS);

  if (wiperState == WIPER_IDLE && cooldownDone) {
    if (dustAlert && rainAlert) {
      startWiperCycle("DUST + RAIN DETECTED");
    } else if (dustAlert) {
      startWiperCycle("DUST DETECTED");
    } else if (rainAlert) {
      startWiperCycle("RAIN DETECTED");
    }
  }
}

// -------------------------------------------------------------------------
// Setup & Main Loop
// -------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);

  pinMode(STEPPER_DIR, OUTPUT);
  pinMode(STEPPER_STEP, OUTPUT);
  pinMode(STEPPER_EN, OUTPUT);
  digitalWrite(STEPPER_EN, HIGH); // Keep A4988 disabled on boot

  pinMode(DUST_LED_PIN, OUTPUT);
  digitalWrite(DUST_LED_PIN, HIGH); // Sharp IR LED off initially

  pinMode(SWITCH_PIN, INPUT_PULLUP);
  pinMode(SWITCH_LED, OUTPUT);

  // Initialize servos to center position (90°, 90°)
  servoX.attach(SERVO_X_PIN);
  servoY.attach(SERVO_Y_PIN);
  servoX.write(posX);
  servoY.write(posY);

  Serial.println(F("=== Dual-Axis Solar Tracker & Automated Wiper Initialized ==="));
}

void loop() {
  unsigned long nowMs = millis();

#if WOKWI_SIMULATION
  bool systemEnabled = (digitalRead(SWITCH_PIN) == LOW);
  digitalWrite(SWITCH_LED, systemEnabled ? HIGH : LOW);
#else
  bool systemEnabled = true;
#endif

  if (!systemEnabled) {
    digitalWrite(STEPPER_EN, HIGH);
    wiperState = WIPER_IDLE;
    if (nowMs - lastTelemetryMs >= 1000) {
      lastTelemetryMs = nowMs;
      Serial.println(F("[SYSTEM OFF] Flip Master Switch ON to resume."));
    }
    return;
  }

  // Pause tracking while wiper is actively sweeping across the panel
  if (wiperState != WIPER_IDLE) {
    updateWiper(nowMs);
  } else {
    updateSolarTracking(nowMs);
    checkContaminants(nowMs);
  }

  // Serial Monitor Telemetry (every 500 ms)
  if (nowMs - lastTelemetryMs >= 500) {
    lastTelemetryMs = nowMs;
    Serial.print(F("LDR[TL:")); Serial.print(ldrTL);
    Serial.print(F(" TR:"));     Serial.print(ldrTR);
    Serial.print(F(" BL:"));     Serial.print(ldrBL);
    Serial.print(F(" BR:"));     Serial.print(ldrBR);
    Serial.print(F("] | Servo X:")); Serial.print(posX);
    Serial.print(F("° Y:"));     Serial.print(posY);
    Serial.print(F("° | Dust:")); Serial.print(dustReading, 2);
    Serial.print(F(" | Rain:"));  Serial.print(rainReading);
    Serial.print(F(" | Wiper:")); Serial.println(wiperState == WIPER_IDLE ? F("IDLE") : F("WIPING"));
  }
}
