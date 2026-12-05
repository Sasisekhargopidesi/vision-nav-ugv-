# Car firmware v0 (23 Nov 2026 pin table v2)

Files
- car_firmware\car_firmware.ino  the ESP32 firmware (compiles for "ESP32 Dev Module", no extra libraries, only Wire)
- bench_console.py               type arm / f 2 / d 90 3 on the laptop; it handles the protocol checksums
- Specification it follows: vedio processing\control\firmware_model.py and protocol.py (90 Python tests pass)

STATUS: compiles. NOT yet run on the car. NOT yet checked against the Python test vectors. Every number marked
"assumed" in the sketch (stop distances, wheel size, servo press angles, steering dead-band) is invented.

Pins (all in one block at the top of the sketch; must match stage3\pins_and_wiring.md v2)
I2C SDA 18 / SCL 19 (PCA9685 0x40, MPU-6050 0x68) | GPS RX2 16 / TX2 17 | TRIG front 21, left 22, right 23, back 25 |
ECHO front 34, left 35, right 32, back 33 | Hall 27 | rail sense 39 | LED 26.

## Upload and first run (car lifted, servos not on the remote yet)
1. Arduino IDE: open car_firmware.ino, board "ESP32 Dev Module", upload. Close the tab and reopen it if you edited the file elsewhere.
2. LED: very fast blink = calibrating the gyro (keep the car still, about 1 s). Slow blink = disarmed and ready. Solid = armed. Fast blink = fault.
3. Close the Arduino Serial Monitor. In a terminal:
       cd "D:\autonomus project\vedio processing"
       .\.venv\Scripts\python.exe "..\firmware\bench_console.py" COM7      (your ESP32 is COM7, CP210x; COM3-COM6 are Bluetooth)
4. A status line prints every second. Check each part before arming:
   - distances F/L/R/B change when you put a hand in front of each sensor (-1 means no echo: wiring fault)
   - yaw stays near 0 at rest, rate near 0; turn the car by hand and yaw changes (clockwise = positive)
   - veto shows what blocks movement. Normal on USB only: "rail/e-stop" (the buck is off or GPIO39 is low)
5. Arm only with the buck/battery on (rail sensed), nothing in front, car lifted: type  arm  then  f 2.
   With USB only and no buck, set REQUIRE_RAIL_SENSE to 0 at the top of the sketch for a bench test. Never 0 on the car.
   For a bench with no Hall sensor spinning, set HALL_REQUIRED to 0 (otherwise forward faults after 1 s with no wheel pulses).
6. Servo angles: the sketch uses release 1500 us / press 1800 us for all four. Calibrate with
   stage3\sketches\pca9685_servo_test first, then put the real numbers in RELEASE_US / PRESS_US and the button order in SERVO_CH.

## Dashboard (read-only sensor check + progress to a GPS target)
dashboard\SENSOR_CHECK_GUIDE.md explains the whole check. Start: dashboard\server.py, then http://127.0.0.1:8765.
Firmware v0.2 sends hardware self-report bits in the T message field "aux" (bit0 PCA9685 answered, bit1 MPU-6050 answered,
bit2 gyro calibrated, bit3 GPS sending NMEA). The laptop control code does not use aux (it was always -1), so nothing else changes.
Logic tests: cd firmware\dashboard ; python -m unittest test_health (29 tests).

## GPS: nothing to "set"
The GPS reports where the car is. It needs a clear sky; the first fix can take several minutes, and it never works indoors.
- The firmware reads the NMEA text from the GPS (GGA gives fix, satellites, hdop, latitude, longitude; RMC gives speed and course)
  and sends it to the laptop once a second as: G,ms,fix,sats,hdop,lat,lon,cog,sog   (lat/lon in 1e-7 degrees).
- bench_console.py shows "GPS fix=1 sats=7 lat=.. lon=..". Fix 0 = no fix yet. Check the numbers on a map.
- The GPS needs no settings; its default 9600 baud is what the firmware uses. No GPS pins other than 16 and 17 are needed.
- A DESTINATION is a different thing: the laptop planner would hold a target latitude/longitude and steer towards it.
  That planner is NOT written yet (the laptop code stores GPS messages but has no waypoint logic).
