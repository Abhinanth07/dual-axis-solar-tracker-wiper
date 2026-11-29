# Contributing

Contributions, calibration notes, Wokwi diagram exports, and hardware improvements are welcome!

## Guidelines

1. **Keep the sketch self-contained:** [solar_tracker_wiper.ino](solar_tracker_wiper/solar_tracker_wiper.ino) should remain directly usable in the Arduino IDE without external non-standard dependencies.
2. **Non-blocking code:** Do not introduce long `delay()` calls inside `loop()`, `updateSolarTracking()`, or `updateWiper()`, as they break servo responsiveness and stepper pulse timing.
3. **Document pin or threshold changes:** If you modify pin constants or default calibration values, update [README.md](README.md), [docs/WIRING.md](docs/WIRING.md), and [docs/CALIBRATION.md](docs/CALIBRATION.md) accordingly.
4. **Verify compilation:** Make sure the sketch compiles cleanly for `arduino:avr:uno` before opening a pull request.
