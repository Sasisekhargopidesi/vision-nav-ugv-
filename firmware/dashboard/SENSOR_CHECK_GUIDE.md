# Sensor check guide (with the dashboard)

Goal: prove, with real numbers, that every part of the finished circuit works over the USB cable.
The dashboard only listens. It never sends a command, so it cannot arm the ESP32 or move the car.

## 0. Once, before you start
1. Re-upload the firmware. It changed today (the `aux` field now reports which chips answered):
   Arduino IDE -> open `D:\autonomus project\firmware\car_firmware\car_firmware.ino` -> board "ESP32 Dev Module" -> port COM7 -> Upload.
2. Close the Arduino Serial Monitor and `bench_console.py`. Only one program can hold the port.
3. Your ESP32 is on **COM7** (Silicon Labs CP210x). COM3 to COM6 are Bluetooth ports, ignore them.
4. Start the dashboard (PowerShell):

       cd "D:\autonomus project\vedio processing"
       .\.venv\Scripts\python.exe "..\firmware\dashboard\server.py"

   Open http://127.0.0.1:8765 in a browser. Leave the PowerShell window open.
   To rehearse without hardware: add `--demo` (fake working car) or `--demo-broken` (fake faults).
5. Put the car on a stand, wheels off the ground, e-stop within reach. Nothing in this guide moves the car.

## 1. How to read the page
| Colour / word | Meaning |
|---|---|
| OK | The page saw this part work, with numbers shown on the card |
| DO THIS | It is reading, but nobody has moved it yet; the card says what to do |
| WAIT | Normal for a moment (calibrating, GPS searching) |
| FAIL | Broken or not wired; the card says which wires to check |
| NO DATA | No telemetry from the ESP32, so nothing can be judged |

"Restart checks" forgets the evidence so you can re-prove everything. "Copy report" copies every card as text.

## 2. Check in this order
| # | Card | What to do | Pass when |
|---|---|---|---|
| 1 | ESP32 USB link | Just wait 3 s | OK, about 20 messages per second |
| 2 | Firmware state | nothing | DISARMED or IDLE, not FAULT |
| 3 | PCA9685 | nothing; the firmware reports it | OK "Answered on I2C at 0x40" |
| 4 | MPU-6050 gyro | Keep the car still for the first second after power-up. Then turn the car by hand 30 degrees or more | OK "Yaw changed by NN deg". Clockwise must make yaw go up |
| 5 | 5 V rail sense | Switch the battery chain on, e-stop released. Press the e-stop, release it | OK when the rail is high; the card notes an e-stop press was seen |
| 6 | Ultrasonic FRONT, LEFT, RIGHT, BACK | One at a time: move a hand slowly 10 to 100 cm in front of the sensor | OK "changed from A to B cm" for all four |
| 7 | Hall | Spin the drive wheel by hand through a magnet | OK "Odometer moved NNN mm" |
| 8 | GPS | Carry the car (and laptop) outdoors with open sky. First fix can take several minutes | OK "Fix 1, N satellites, HDOP", and the latitude and longitude match your spot on a map |

Distances to expect: about 2 to 400 cm. 999 means nothing in range. -1 means no echo at all.

## 3. If a card fails
| Card says | Most likely cause | Check |
|---|---|---|
| No telemetry at all | wrong port, old/other sketch, port busy | port list on the page; re-upload car_firmware; close Serial Monitor |
| PCA9685 no answer at 0x40 | SDA/SCL swapped or loose, no 3.3 V | SDA = GPIO18, SCL = GPIO19, PCA VCC = 3V3, GND. Reboot the ESP32 |
| MPU-6050 no answer at 0x68 | same I2C bus problem, or GY-521 power | same wires; address 0x68 means AD0 to GND |
| Gyro fault | wire came loose, or the car moved during calibration | re-seat wires, power-cycle with the car still |
| Ultrasonic -1 | TRIG/ECHO wrong, sensor not powered, divider wrong | TRIG pins 21/22/23/25, ECHO 34/35/32/33, sensor 5 V from the ESP32 5V pin, 1k + 2k divider on ECHO |
| Ultrasonic stuck at one number | echo shorted, or a wall right in front | the card stays DO THIS until the distance changes |
| Hall DO THIS forever | magnet too far, module not powered | 3V3, GND, OUT to GPIO27, magnet within a few mm |
| Rail NOT sensed | USB only, buck off, e-stop pressed, divider wrong | normal with USB only; with the battery chain on, measure the divider middle point (about 3.3 V) |
| GPS "no NMEA" | GPS TX not on GPIO16, no power, wrong baud | GPS TX -> GPIO16, GPS RX -> GPIO17, VCC, GND; run `stage3\sketches\gps_test` to see raw text |
| GPS "no fix yet" | indoors / no sky | go outside and wait |

## 4. Save the result
Click "Copy report" and paste it into `D:\autonomus project\stage3\measurements.md` under a new dated heading.
That report is the evidence that Blocks 2 to 7 pass. Anything not OK stays "not verified".

## 5. What this does NOT prove
- The servos pressing the right remote buttons (Block 3; use the servo test sketch).
- The gyro scale: after the car is driven through a real 90 degree turn, check yaw shows about 90.
- Wheel size / `MM_PER_PULSE`: roll the car exactly 1 m and read the odometer.
- GPS accuracy: expect 2 to 5 m error with a good fix.
- The ultrasonic stop distances while moving.

## 6. Tracking progress towards coordinates (right-hand panel)
1. Get the target: in Google Maps, right-click the spot and click the numbers at the top to copy "latitude, longitude".
2. Paste into the box, press Set target. The arrival radius (default 3 m) is the distance that counts as arrived.
3. Needs a GPS fix. The page shows distance, bearing, and one of:
   - **Heading TOWARD** the target (travel direction within 30 degrees of the target direction)
   - **Moving ACROSS** (30 to 120 degrees off)
   - **Moving AWAY** (more than 120 degrees off)
   - **Not moving** (moved less than the GPS noise, about 2 to 3 m, in 12 s)
   - **Arrived**
4. The verdict is computed from where the car really went in the last 12 seconds, so it needs about 5 s of movement.
5. Safe rehearsal without driving: press "Test: target 30 m north of the car", then carry the car 30 m north.
   The verdict should turn to TOWARD, then Arrived. Walk south and it should say AWAY.

Important: this panel only WATCHES. The car does not drive to the target yet. That needs a planner on the laptop that turns
"target bearing minus car bearing" into drive commands. It does not exist yet.
