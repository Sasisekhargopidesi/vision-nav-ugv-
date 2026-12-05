# Vision-guided autonomous ground vehicle (ESP32 + YOLO + GPS + gyro)

A laptop webcam and a YOLO model decide where a ground vehicle may go. An ESP32 safety layer checks four ultrasonic
sensors, a gyro (MPU-6050 heading), a wheel Hall sensor (odometry) and GPS, and then carries out the command through a
four-direction actuator interface: **forward, back, left, right**.

**Actuators.** The first actuator is non-invasive: four servos press the buttons on the vehicle's **own remote control**,
so the vehicle's electronics are never modified (this is what is built and being tested). Because the firmware only
asks for forward / back / left / right, the same layer can be replaced by direct motor control (motor driver or ESC plus
steering). That upgrade is **planned, not built**; see the Roadmap.

> **Status: work in progress. Not a finished or safety-certified system. See "What is and is not verified" below.**
> **Never put a child in the car. Test with the wheels off the ground and an emergency stop in your hand.**

## How it works

```
 webcam --> YOLO --> left / centre / right status --> camera advice (FORWARD / LEFT / RIGHT / STOP / UNCERTAIN)
                                                              |
 ESP32 --(USB, 20 Hz telemetry: 4 ultrasonic distances, yaw, vetoes)--> Autopilot (fusion) --> Driver (arming, time limit)
                                                              |
 laptop --(USB, "drive heading X for 400 ms" / "stop")--> ESP32 --I2C--> PCA9685 --> 4 x SG90 servos --presses--> remote
```

Principle: **the laptop recommends, the ESP32 decides.** The firmware only moves while armed, stops on its own if the
laptop goes quiet for 0.5 s, and vetoes motion from its own ultrasonic, gyro, wheel-sensor and 5 V-rail checks.
The camera can never override a veto. The sonar can override the camera, and STOP always wins.

## Hardware (see [stage3/](stage3/) for the full plan, pin table and wiring)

ESP32 (38-pin) · PCA9685 servo driver · 4 x SG90 servos · 4 x HC-SR04 ultrasonic (front, left, right, back) ·
MPU-6050 gyro · Hall sensor + magnets on a wheel · NEO-M8N GPS · 2 x 18650 + LM2596 buck (5 V) · fuse and latching
e-stop in the battery line.

- Wiring and pins: [stage3/pins_and_wiring.md](stage3/pins_and_wiring.md), diagram [stage3/final_circuit.svg](stage3/final_circuit.svg)
- Complete circuit plan and build order: [stage3/final_circuit_plan.md](stage3/final_circuit_plan.md)
- Test sketches for each part: [stage3/sketches/](stage3/sketches/)
- Real measurements (only what was measured): [stage3/measurements.md](stage3/measurements.md)

## Repository layout

| Folder | What it holds |
|---|---|
| `vedio processing/` | Laptop side (Python): camera, YOLO, decision logic, autopilot, driver, simulator, tests. *(folder name has a typo; kept for now)* |
| `firmware/car_firmware/` | ESP32 firmware (Arduino C++), the C++ port of `control/firmware_model.py` |
| `firmware/dashboard/` | Read-only web UI: are all sensors working? is the car heading to the target coordinates? |
| `stage3/` | Circuit plan, pin table, wiring diagram, bench-test sketches, measurements |
| `*.docx` | Original design documents (control plan, navigation addendum, how it works) |

## Quick start (Windows, Python 3.11+)

```
cd "vedio processing"
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
.venv\Scripts\python.exe -m unittest discover -s tests -t .     # 190 tests, no hardware needed
.venv\Scripts\python.exe drive.py --sim                         # whole flow with a FAKE car, real webcam + YOLO
```

Then, in this order (details and pass criteria in [DRIVE_TEST_PLAN.md](vedio%20processing/DRIVE_TEST_PLAN.md)):

1. `drive.py --sim` : simulator, no hardware.
2. `drive.py` : dry run with the real ESP32. Nothing is armed or driven; it only shows what it would send.
3. `drive.py --live` : the real car, **lifted**, e-stop in hand. Arm with `A`, go with `G`, emergency stop with `SPACE`.

The YOLO weights (`yolo11n.pt`) are downloaded automatically on first run and are not stored in this repo.

ESP32 firmware: open `firmware/car_firmware/car_firmware.ino` in Arduino IDE (board "ESP32 Dev Module", 115200 baud).
Details and the serial protocol: [firmware/README.md](firmware/README.md).

Sensor check UI (run with the ESP32 on USB):

```
python firmware\dashboard\server.py            # then open http://127.0.0.1:8765  (add --demo to try it without hardware)
```

Guide: [firmware/dashboard/SENSOR_CHECK_GUIDE.md](firmware/dashboard/SENSOR_CHECK_GUIDE.md).

## What is and is not verified

Verified (with real numbers):
- 190 laptop unit/integration tests pass (protocol, ESP32 link, direction engine, obstacle analysis, autopilot, driver, a Python model of the firmware). Dashboard logic: 29 more tests.
- The whole laptop flow runs against a **simulated** car, including a real-webcam + YOLO run (the camera advised STOP throughout, so driving behaviour is proven only by tests that inject camera advice).
- The firmware **compiles** (about 311 KB flash, 25 KB RAM).

NOT verified:
- The firmware has not been confirmed running on a board with the car's sensors. (An upload to the author's board failed with a corrupted bootloader; board or USB power is suspected.)
- The servos have not been mounted on the remote. Servo angles, button order, steering dead-band (6 / 2 degrees), turn step (30 degrees), stop distances (100 / 110 / 180 cm), wheel size and the placeholder heading controller are **assumed values**.
- GPS is not used for driving yet; the dashboard only watches progress towards coordinates.
- A webcam cannot see everything or measure distance, and the ultrasonic sensors see a narrow cone. The car cannot turn on the spot and never reverses by itself.

## Safety

- Keep the car **lifted** for first tests. No child in or near the car, ever.
- A hardware e-stop (latching, in the battery + line) is the real emergency stop. `SPACE` in the video window only works while that window has focus.
- Camera detection alone is not a safety system.
- The default mode is a dry run; moving the real car requires `--live` and two deliberate key presses; a driving session ends by itself after 20 s.

## Roadmap (not built yet)

- Direct motor control as a second actuator backend (forward / back / left / right, speed limits, ramping). Needs its own power stage, current limits and a hardware cut-off before any test.
- Reversing and manoeuvres: the firmware accepts a back command, but the autopilot never reverses by itself yet. A vehicle with differential drive could also turn on the spot; the remote-steered car cannot.
- GPS waypoint driving: GPS is read and shown on the dashboard today, but it does not steer the vehicle. The gyro is used for the heading hold inside the firmware (placeholder controller, not yet tuned).
- Closing the loop with the wheel odometry and calibrating the gyro scale, wheel size and stop distances on the real vehicle.

## Licence

This project's own code is released under the [MIT License](LICENSE).

Third-party note: the YOLO library used for detection (Ultralytics, and the YOLO11 weights it downloads) is licensed under
AGPL-3.0 and is **not** included in this repository; you install it separately (`requirements.txt`). Anyone who uses or
distributes this project together with Ultralytics must comply with Ultralytics' licence terms.
