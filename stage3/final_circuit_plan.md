# Vehicle - complete circuit plan (Stage 3), v2, 23 Nov 2026

Status: DRAFT. Pin assignment revised per user request: I2C SDA GPIO18 / SCL GPIO19; Front/Left TRIG GPIO21 / GPIO22. Physical rewiring and a scan on the new I2C pins are not yet confirmed. Earlier measurements use the previous mapping. Numbers marked "assumed" are not measured on this car.
Companion files: final_circuit.svg (whole-circuit diagram, open in a browser), pins_and_wiring.md (pin table, wire-by-wire), measurements.md (real readings), sketches/ (test sketches).

## 1. What the circuit does, in one paragraph
A laptop (webcam + YOLO + planner) decides a target heading and sends it over USB to an ESP32. The ESP32 decides whether anything may
move (arming, watchdog, ultrasonic veto), steers using a gyro, and presses the buttons on the vehicle's own remote with four small servos
(driven through a PCA9685). Ultrasonic sensors, gyro, wheel Hall sensor and GPS report back to the ESP32. The car's electronics are not touched (Path A).

## 2. Three power areas (keep them separate)
| Area | Source | Feeds | Notes |
|---|---|---|---|
| Battery 7.4 V | 2 x 18650 in series (6.0-8.4 V; cells assumed protected) | fuse -> e-stop -> buck input ONLY | Fuse and e-stop only in the + wire |
| 5.0 V rail | LM2596 buck, set to 5.00 V | PCA9685 V+ (servos), rail-sense divider | E-stop cuts this rail. CHANGE 1 Dec 2026: the user powers the 4 x HC-SR04 from the ESP32 5V pin (USB 5 V) instead. OK for about 60 mA; this line must never be joined to the buck 5 V. Only GND is shared |
| 3.3 V rail | ESP32 3V3 pin (ESP32 powered from laptop USB) | PCA9685 VCC (logic), GY-521, Hall module, GPS | ESP32 VIN / 5V pins are NOT connected to the buck |
Ground is common to all three (buck OUT-, ESP32 GND, every module GND).
Current budget (assumed): servos about 0.65 A each when stalled (usually one or two pressed at a time), HC-SR04 about 15 mA each. Buck module rating 3 A (assumed).

## 3. Every part, what it does, how it connects
### Power block
| Part | What it does | Connects to |
|---|---|---|
| 2 x 18650 + holder | energy store | holder red -> fuse, holder black -> buck IN- |
| 5 A fuse + holder | blows on a short so wires/cells do not overheat | battery + -> fuse -> e-stop |
| E-stop (latching, NC) | pressing it cuts battery + (servos and sensors lose power) | fuse out -> e-stop A, e-stop B -> buck IN+ |
| LM2596 buck | turns 7.4 V into steady 5.0 V | IN+/IN- from battery chain; OUT+ = 5 V bus, OUT- = GND bus |
| C1 1000 uF 16 V | smooths the buck output | across buck OUT+/OUT- (long leg +, stripe -) |
| C2 1000 uF 16 V | soaks up servo current spikes | across PCA9685 V+ and GND |
### Brain
| Part | What it does | Connects to |
|---|---|---|
| ESP32 38-pin | runs arming, watchdog, heading loop, sensor reading, telemetry | USB to laptop; pins per section 4 |
| USB cable | power + data link to the laptop | ESP32 USB port |
| Status LED + 1 kOhm | shows state (armed / simulation / fault) | GPIO26 -> 1k -> LED anode, cathode -> GND |
### Servo block
| Part | What it does | Connects to |
|---|---|---|
| PCA9685 | generates the servo pulses for 4 servos over I2C | VCC = 3V3, GND, SDA = GPIO18, SCL = GPIO19, V+ = 5 V rail |
| 4 x SG90 servos | press forward / back / left / right on the remote | PCA9685 channels 0-3 (brown/black GND, red V+, orange signal) |
| Remote (own battery) | the car's real controller; its buttons are pressed | not wired electrically. Buttons P and S are never pressed (function unknown) |
### Sensors
| Part | What it does | Connects to |
|---|---|---|
| 4 x HC-SR04 (front, left, right, back) | distance for the ultrasonic veto | VCC 5 V rail, GND, TRIG from ESP32, ECHO through a divider |
| 4 x divider (1k top, 2k to GND) | brings the 5 V echo down to about 3.3 V so the ESP32 pin is safe | ECHO -> 1k -> node -> GPIO; node -> 2k -> GND |
| MPU-6050 (GY-521) | gyro: how fast the car turns, integrated to heading | VCC 3V3, GND, SDA 18, SCL 19 (address 0x68) |
| Hall module + 6 magnets | counts wheel pulses: distance driven, "is it moving" | VCC 3V3, GND, OUT -> GPIO27 |
| NEO-M8N GPS | position and course (outdoors only) | VCC 3V3 (check board), GND, GPS TX -> GPIO16, GPS RX -> GPIO17 |
### Safety sensing
| Part | What it does | Connects to |
|---|---|---|
| 5 V rail-sense divider (1k + 2k) | ESP32 sees the rail drop when the e-stop is pressed and disarms | buck OUT+ -> 1k -> node -> GPIO39; node -> 2k -> GND |
| Battery monitor (optional, 4k + 1k) | reads pack voltage | pack + -> 4k -> node -> GPIO36; node -> 1k -> GND (not built yet) |
| Later: wireless e-stop (GPIO4), limit switches (GPIO14), PCA9685 OE (GPIO13) | extra stops | reserved only |

## 4. Pin table (ESP32 GPIO)
I2C SDA 18, SCL 19 | GPS RX2 16, TX2 17 | TRIG front 21, left 22, right 23, back 25 | ECHO front 34, left 35, right 32, back 33 |
Hall 27 | rail sense 39 | status LED 26 | reserved: 36, 13, 14, 4. Avoid 0, 2, 5, 12, 15, 6-11, 1, 3.

## 5. Overall picture
    LAPTOP (webcam, YOLO, planner) <== USB ==> ESP32 ---I2C---> PCA9685 ---> 4 servos ---press---> REMOTE ---radio---> CAR
                                                |  \---> 4 x HC-SR04 (via dividers), Hall, GPS(UART), LED
                                                |  <--- GY-521 gyro (I2C)
    7.4 V battery -> fuse -> E-STOP -> LM2596 (5.0 V) -> servos (PCA9685 V+) + HC-SR04 VCC
    ESP32 3V3 -> PCA9685 logic, GY-521, Hall, GPS            GND common everywhere

## 6. Build order and status (22 Nov 2026)
| Block | What | Status |
|---|---|---|
| 1 | Power chain, buck 5.0 V, e-stop cut test | done (user-reported 5.0 V; e-stop cut passed) |
| 2 | PCA9685 + I2C | user reports working on prior GPIO21/22 mapping; scan on new GPIO18/19 mapping pending |
| 3 | Servos on the remote | NEXT (bench servo first, then mount on the remote) |
| 4 | Ultrasonic x4 | user reports working on prior mapping; Front/Left TRIG remap to GPIO21/22 must be checked |
| 5-7 | Gyro, Hall, GPS | user reports working; numbers not yet recorded |
| 8 | Everything together, floor tests | Firmware v0 exists (D:\autonomus project\firmware\car_firmware, compiles, not run yet; see firmware\README.md). Next: upload, bench-check sensors with bench_console.py. Laptop driver exists (vedio processing\drive.py, tested only in the simulator; staged plan in vedio processing\DRIVE_TEST_PLAN.md) |

## 7. Safety rules
No child in the car, ever. Nothing moves until armed. First tests with the car lifted. Hardware e-stop in the battery + line; wireless e-stop before any test out of reach.
Camera detection alone is not a safety system. Never connect the buck 5 V to ESP32 VIN while on USB.
