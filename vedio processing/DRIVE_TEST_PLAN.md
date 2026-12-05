# Drive test plan: camera + YOLO + ultrasonic -> direction -> servo presses

Program: `drive.py` (this folder). Run everything from here with the project Python:

    cd "D:\autonomus project\vedio processing"
    .\.venv\Scripts\python.exe drive.py --sim      # stage 1
    .\.venv\Scripts\python.exe drive.py            # stage 2 (dry run)
    .\.venv\Scripts\python.exe drive.py --live     # stage 3 (real car)

Click the video window before pressing keys. A = arm, G = go/pause, SPACE = emergency stop, Q = quit.
The physical e-stop is the real emergency stop: SPACE only works while the window has focus.

## What the flow does, every video frame
1. Webcam frame -> YOLO -> LEFT / CENTRE / RIGHT status -> camera advice (FORWARD / LEFT / RIGHT / STOP / UNCERTAIN)
2. ESP32 telemetry (20 Hz): ultrasonic front / left / right / back, yaw, firmware veto flags
3. `control/autopilot.py` fuses them (the sonar can override the camera; STOP always wins)
4. `control/driver.py` sends a drive command valid for 400 ms (or STOP), only while armed and driving
5. The ESP32 firmware checks its own vetoes and presses the remote's buttons through the servos

The car never reverses by itself. It can only steer while moving forward.

## Stage 0: before anything
- [ ] Firmware v0.2 uploaded, dashboard report (firmware\dashboard\SENSOR_CHECK_GUIDE.md) all OK, report pasted into stage3\measurements.md
- [ ] Servo test done (Block 3): the real servo angles and button order are put into the sketch. Until then "servos pressing" is a guess
- [ ] Laptop tests pass: `.\.venv\Scripts\python.exe -m unittest discover -s tests -t .`  (190 tests)

## Stage 1: simulator (no car, safe). Pass criteria in brackets
1. `drive.py --sim`. Wait about 2 s. [Panel shows ultrasonic F/L/R/B 250 and state DISARMED]
2. Press A. [ARMING, then ARMED]
3. Press G. Point the webcam at an empty space. [DRIVING, "servos pressing: FWD" when the camera says FORWARD]
4. Put your hand or a chair close in front of the webcam. [camera says STOP or a side; servos release or steer]
5. Press 1 (obstacle 150 cm ahead). [plan changes to LEFT or RIGHT with reason "ultrasonic: obstacle ...", the car turns, the obstacle disappears after about 25 degrees, FWD resumes]
6. Press 5 (obstacle 70 cm ahead). [STOP, nothing pressed. Press 5 again to clear]
7. Press 2 then steer the camera so it says LEFT. [it refuses to steer left: STOP with "left side has only 25 cm"]
8. Press SPACE. [DISARMED, nothing pressed]
9. Press A, G, then wait 20 s. [auto-stop "Time limit ... reached"]

## Stage 2: dry run with the real ESP32 (nothing is armed or driven)
Plug the ESP32 in, close every other program using the port, run `drive.py`.
- [ ] Panel shows real ultrasonic numbers; wave a hand in front of each sensor and watch that sensor's number change
- [ ] Turn the car by hand: yaw changes (clockwise = positive)
- [ ] "DRY RUN would send: D ... GO" appears when the way is clear, "S (stop)" when not
- [ ] If the panel says NO TELEMETRY: wrong port, firmware not uploaded, or another program holds the port

## Stage 3: live, car LIFTED (wheels off the ground), servos mounted on the remote
Have the e-stop in your hand. Nobody in or near the car. Run `drive.py --live`.
1. Press A. [ARMED; the ESP32 LED goes solid. If it refuses, the message says why: gyro / rail / PCA9685]
2. Press G with a clear view. [the forward servo presses, the wheels spin; the Hall sensor sees pulses. Stops by itself after 20 s]
3. Hold a hand 60 cm in front of the FRONT sonar. [wheels stop]
4. Put a chair in view so the camera says LEFT or RIGHT. [matching steering servo presses while forward]
5. Hide the webcam with your hand. [camera becomes UNCERTAIN: wheels stop]
6. Close the video window or pull the USB cable while driving. [wheels stop within about 0.5 s (ESP32 watchdog)]
7. Press SPACE. [servos release at once]
8. Press the e-stop. [servos lose power; the ESP32 disarms. Release it and arm again]
Record in stage3\measurements.md what happened, with the panel numbers. Anything not tested stays "not verified".

## Stage 4: on the floor (only after stage 3 passes)
Open flat space, slow area, e-stop in hand, no child in or near the car. Short runs (default limit 20 s).
Expect problems here that cannot show on a stand: turning rate, stopping distance, camera mounting angle.

## Known limits (honest list)
- Servo angles, button order, steering dead-band (6/2 deg), turn step (30 deg), stop distances (110 / 180 cm) are ASSUMED. Tune them after stage 3.
- A webcam cannot see everything and cannot measure distance. The sonars see only a narrow cone at about 2-200 cm.
- The car cannot turn on the spot, so if something appears closer than about 110 cm ahead it can only stop. It never reverses itself.
- GPS is not used for driving yet. The dashboard (firmware\dashboard) only watches progress towards coordinates.
- The simulator checks the logic. It says nothing about the real car's speed, turning or braking.
- The laptop commands are the second safety layer. The first is the ESP32 firmware vetoes and the physical e-stop.
