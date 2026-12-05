# Stage 3 measurements log (real numbers only; mark anything invented as "assumed")

## Pin map change - 23 Nov 2026 (not a measurement)
The user requested I2C SDA = GPIO18 and SCL = GPIO19 for the PCA9685 and MPU-6050. Front/Left HC-SR04 TRIG are reassigned to GPIO21/GPIO22; Right/Back remain GPIO23/GPIO25. Earlier readings below are historical and used the previous pin map. The new I2C scan and affected TRIG wiring have not yet been reverified; no new pass is recorded here.

## Block 1 - power chain
| Date | Item | Value | Result |
|---|---|---|---|
| 16 Nov 2026 | Block 1A checks (cells, fuse, e-stop NC, LM2596 shorts, built-circuit continuity) | reported "all passed", no numbers given | pass (user-reported) |
| 16 Nov 2026 | Buck output, first reading | "5-6 V" (not steady spec) | FAIL (target 5.00 +/- 0.05 V) |
| 16 Nov 2026 | Buck output after "charge" | 6.49 V | FAIL - screw set too high |
| 16 Nov 2026 | Battery pack voltage (2 cells in series) | 6.87 V (about 3.43 V per cell, assumed equal) | LOW - pack not fully charged (full = ~8.4 V) |
| 16 Nov 2026 | E-stop pressed, 1k load on buck output | fell below 0.5 V | pass |
| 16 Nov 2026 | Buck output set | 5.0 V (user-reported to 1 decimal) | pass |
| | Output returns to 5.0 V when e-stop released | pending | |
| | Per-cell voltages | pending | |
| | E-stop second contact block? | pending | |

Notes: cells assumed protected (user decision, not verified). Buck needs headroom above 5 V; LM2596 dropout assumed 1.5-2 V, so pack should be near full before final setting is trusted.

## Block 2 - PCA9685 / I2C (PARKED, UNRESOLVED as of 17 Nov 2026)
- Sketches in stage3/sketches: pca9685_servo_test, i2c_diag, pin_toggle_21_22 (historical), pin_toggle_18_19, pins_idle_input, i2c_bitbang_scan.
- Result: Wire scan found nothing (GY-521 and PCA9685 both tried, SDA/SCL swapped, 10/100 kHz). Bit-bang scan on GPIO21/22 and on GPIO25/26 gave 126 false ACKs with no ESP32 pull-ups and 0 ACKs with them: no external pull-up seen at the ESP32 pin and no device answering.
- User-reported: pin toggle test passed, 3.3 V seen on device SDA/SCL with jumpers removed, jumpers swapped. Not verified by numbers or photos.
- Not yet done: null experiment (jumpers unplugged, compare), pull-up resistance check on device (SDA-VCC, SCL-VCC, power off), photos of the wiring.
- Must be resolved before Block 3 (servos on the remote) because the servos run through the PCA9685.

## Update 23 Nov 2026 (user-reported, no numbers given yet)
- User says: all sensors working now, the gyro (which was stuck on I2C) works, the buck converter works. Cause of the earlier I2C failure: not reported.
- Still needed to count as verified: I2C scan addresses seen (expect 0x40 PCA9685, 0x68 GY-521), what fixed it, buck voltage with a charged pack, ultrasonic distances vs ruler, Hall pulse count, GPS sentences.
- Block 2 status: treat as resolved once the scan output with 0x40 and 0x68 is pasted here.
