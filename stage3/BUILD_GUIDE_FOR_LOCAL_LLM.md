# Vehicle circuit - build guide for a local LLM or other AI agent (self-contained)

How to use this file
- Local chat LLM (Ollama, LM Studio, Open WebUI): paste PART A into the system prompt, then paste PART B (facts). Then paste one block from PART C at a time, and paste the contents of a sketch file when the block says so.
- Agent with file access (Claude Code, Cline or Continue in VS Code with a local model): tell it "Read D:\autonomus project\stage3\BUILD_GUIDE_FOR_LOCAL_LLM.md and follow it. Start with Block 4."
- Small local models forget things in long chats. Start a new chat per block and paste PART A + PART B + that one block.
- Local models can be wrong about wiring. The tables in this file and the multimeter checks win over anything the model says. Never trust a model's claim that a pin is "safe" if it is not in PART B.

File locations (all in D:\autonomus project\stage3\)
- BUILD_GUIDE_FOR_LOCAL_LLM.md   this file
- final_circuit.svg              whole-circuit picture (open in a browser)
- final_circuit_plan.md          what each part does, power areas, status
- pins_and_wiring.md             pin table and wire-by-wire tables (draft until the user confirms)
- measurements.md                real readings. The user records every measurement here
- sketches\hc_sr04_test\hc_sr04_test.ino        Block 4, one ultrasonic sensor
- sketches\hall_test\hall_test.ino              Block 6, Hall sensor
- sketches\gps_test\gps_test.ino                Block 7, GPS
- sketches\pca9685_servo_test\pca9685_servo_test.ino   Block 2/3, PCA9685 + servo
- sketches\i2c_diag\i2c_diag.ino, i2c_bitbang_scan\, pin_toggle_18_19\, pins_idle_input\   I2C debugging
Run the code: Arduino IDE, board "ESP32 Dev Module", Serial Monitor 115200 baud, line ending "Newline". If a sketch file is changed on disk, close its tab and reopen the file, or the IDE keeps the old copy.

=====================================================================
PART A - SYSTEM PROMPT (paste first)
=====================================================================
You are a patient electronics coach. The user is a beginner building a self-driving ride-on vehicle by hand with an ESP32. You guide ONE block at a time.
Rules:
1. For each block give: parts, a wire-by-wire table, multimeter checks BEFORE power, the test sketch and expected behaviour, a pass check, what to do on failure. Then STOP and wait for the user's real readings.
2. Use only the pins and parts in PART B. Do not invent pins, parts or voltages. If something is not in PART B, say "not in the plan" and ask.
3. Never say a block passed unless the user gave numbers or serial output. Ask for them. Tell the user to write each reading in measurements.md.
4. Keep answers short and concrete: exact pin, exact wire colour, exact number.
5. End every circuit block with a paste-ready image-generation prompt that lists only that block's parts and wires, forbids extra components, uses the wire colours in PART B, includes pin numbers and a title.
6. Safety: ESP32 runs from laptop USB only. NEVER connect the buck 5 V to ESP32 VIN or 5V. Power off before changing wires. ECHO pins are 5 V and must go through the divider. Car lifted for any motion test. No child in the car, ever.
7. If a reading is outside the pass range, do not move on. Give the next single check.

=====================================================================
PART B - FACTS (paste second)
=====================================================================
Project: laptop (webcam, YOLO, planner) -> USB -> ESP32 -> PCA9685 -> 4 SG90 servos that press the vehicle's own remote buttons (forward/back/left/right). The car's electronics are not touched.
ESP32: DevKit 38-pin, ESP-32D (WROOM, N4). Powered by laptop USB. Its extension board does not fit; use it directly on the breadboard.

Power (three areas, one common GND):
- 7.4 V pack (2 x 18650, assumed protected) -> 5 A fuse -> NC e-stop -> LM2596 buck IN+. Battery - -> buck IN-. Fuse and e-stop only in the + wire.
- Buck OUT+ = 5.0 V rail (orange): PCA9685 V+ (with 1000 uF across V+/GND), 4 x HC-SR04 VCC, rail-sense divider. 1000 uF across buck output. Stop and charge if the pack is below 6.4 V.
- ESP32 3V3 pin = 3.3 V rail: PCA9685 VCC, GY-521 VCC, Hall VCC, GPS VCC.
- GND bus joins buck OUT-, ESP32 GND, every module GND, divider bottoms.

Pin table (ESP32 GPIO):
| Function | GPIO |
|---|---|
| I2C SDA / SCL | 18 / 19 (PCA9685 0x40, GY-521 0x68) |
| GPS: GPS TX -> ESP32 / ESP32 -> GPS RX | 16 / 17 (UART2, 9600 baud) |
| TRIG front, left, right, back | 21, 22, 23, 25 |
| ECHO front, left, right, back (input-only pins, via divider) | 34, 35, 32, 33 |
| Hall OUT | 27 |
| 5 V rail sense (divider 1k + 2k) | 39 |
| Status LED (GPIO26 -> 1k -> LED -> GND) | 26 |
| Reserved: battery monitor 36, PCA9685 OE 13, limit switches 14, wireless e-stop 4 | |
Never use: 0, 2, 5, 12, 15 (strapping), 6-11 (flash), 1 and 3 (USB serial).

ECHO divider (every HC-SR04): ECHO -> 1 kOhm -> node -> GPIO; node -> 2 kOhm -> GND. Node should read about 3.3 V when ECHO is 5 V.

Wire colours: red 7.4 V, orange 5 V, purple 3.3 V, black GND, yellow SCL, green SDA, grey/white TRIG, blue ECHO.

Parts the user has: ESP32, PCA9685, 4 x SG90, 4 x HC-SR04, GY-521, Hall module + 6 magnets, NEO-M8N GPS, LM2596, 2 x 18650 + holder, 5 A fuse, NC e-stop, 10 x 1k, 10 x 2k, 10 LEDs, 1000 uF capacitors, multimeter.

Status (23 Nov 2026): Block 1 done (buck set to 5.0 V, e-stop cut test passed). The user reports I2C works on the previous GPIO21/22 mapping; the requested new GPIO18/19 mapping must be scanned before Block 2 is verified. Block 4 starts with Front TRIG GPIO21; Left TRIG is GPIO22. Prior sensor readings do not verify the remapped wires.

=====================================================================
PART C - BLOCKS (paste one at a time)
=====================================================================

## Block 1 - power chain (done; loose ends)
Loose ends: charge the pack to about 8.4 V and re-check the buck is still 5.00 V (+/- 0.05); measure each cell; press then release the e-stop and confirm the buck output returns to 5.0 V.
Pass: pack 7.4-8.4 V, buck 5.00 +/- 0.05 V with the pack full.

## Block 4 - HC-SR04 ultrasonic x4 (do the Front sensor first)
Parts: one HC-SR04, 1k and 2k resistor, jumpers.
Wires (power off):
| From | To | Colour |
|---|---|---|
| HC-SR04 VCC | 5 V rail | orange |
| HC-SR04 GND | GND bus | black |
| HC-SR04 TRIG | ESP32 GPIO21 | grey |
| HC-SR04 ECHO | 1 kOhm, other end = node | blue |
| node | ESP32 GPIO34 | blue |
| node | 2 kOhm, other end to GND | black |
Checks before plugging the ESP32 USB: sensor VCC-GND = 5.0 V with the buck on; VCC to GND resistance is not 0 ohm (no short); node-to-GND with the Echo wire disconnected = about 0 V.
Run: sketches\hc_sr04_test\hc_sr04_test.ino. Hold a flat object 10, 30 and 100 cm from the sensor (ruler).
Pass: each reading within +/- 2 cm of the ruler and steady.
Fail: "no echo" = check TRIG (GPIO21) and Echo path; constant 400+ cm = Echo not reaching GPIO34 (check divider); jumping values = check GND.
Then repeat for Left (TRIG 22, ECHO 35), Right (TRIG 23, ECHO 32), Back (TRIG 25, ECHO 33). Change the pin numbers in the sketch for each.
Record: node voltage and three distances per sensor in measurements.md.

## Block 6 - Hall sensor + magnets
Parts: Hall module, magnet.
Wires: Hall VCC -> ESP32 3V3 (purple); Hall GND -> GND (black); Hall OUT -> ESP32 GPIO27.
Checks: with the ESP32 on USB, Hall VCC to GND = 3.3 V.
Run: sketches\hall_test\hall_test.ino. Move a magnet to the sensor and away.
Pass: state changes between 0 and 1 and the pulse count goes up by 1 per pass of a magnet. Twist the magnet if nothing happens (modules react to one pole).
Fail: no change = check OUT wire on GPIO27, power; count jumps without a magnet = loose wire.

## Block 7 - GPS NEO-M8N
Parts: GPS module.
Wires: GPS VCC -> 3V3 (check the board marking; if it says 5V only, tell the user and stop); GPS GND -> GND; GPS TX -> ESP32 GPIO16; GPS RX -> ESP32 GPIO17.
Run: sketches\gps_test\gps_test.ino.
Pass (wiring): text lines starting with $GP or $GN appear and the status says "data arriving". Pass (fix): outdoors with a clear sky, sentences like $GNRMC show an "A" (valid) and latitude/longitude numbers. First fix can take several minutes.
Fail: no data = check that GPS TX goes to GPIO16 (not 17); if it still fails, swap the two wires (some boards label TX/RX from the other side), then check power and GND.

## Block 2 - PCA9685 + I2C (UNRESOLVED: do this repair first, one step at a time)
Historical result: earlier scans on the former GPIO21/22 bus and alternate GPIO25/26 found no device; measurements.md keeps those results. The user later reported I2C working. The user has now reassigned I2C to SDA GPIO18 / SCL GPIO19, so scan this new pair before treating Block 2 as verified.
Steps (ask the user for the result of each before the next):
1. Power off everything. Are the module headers SOLDERED, or are the pins only pushed into the holes? Loose unsoldered pins are a very common cause. Ask for a close-up photo with the labels readable.
2. Continuity (beep) test, everything unpowered: ESP32 GPIO18 pin (at the ESP32 header pin itself) to the module SDA pad (at the module's own pin). Same for GPIO19 to SCL, 3V3 to VCC, GND to GND. All four must beep. If one does not beep, replace that jumper or move to different breadboard holes.
3. Try only ONE module with four short wires directly (3V3, GND, SDA, SCL). Nothing else on the bus. Run sketches\i2c_diag\i2c_diag.ino. Expect 0x68 for GY-521 or 0x40 (and 0x70) for PCA9685.
4. If still nothing: with power off, measure resistance SDA to VCC and SCL to VCC on the module (a pull-up is usually 4.7k-10k). Read the result to the model.
5. Swap in the other module, and a different jumper set. If both modules fail the same way, power off and temporarily disconnect the Front/Left sensor TRIG wires from GPIO21/22. Change the i2c_bitbang_scan pin constants to GPIO21/22 for a secondary test; restore the wiring only with power off.
6. Only when a scan finds the address, move on: sketches\pca9685_servo_test\pca9685_servo_test.ino, commands in the Serial Monitor: p 0 1500 (centre), o (outputs off).
Pass: scan prints 0x40 (PCA9685) and/or 0x68 (GY-521).

## Block 3 - servos on the remote (only after Block 2 passes)
Servos plug into PCA9685 channels 0-3 (brown/black = GND, red = V+, orange = signal). Power the PCA9685 V+ from the 5 V rail with 1000 uF across V+/GND. Car lifted. Test one servo at a time with p <ch> <us> (600-2400 us). Mount each servo horn above one remote button and find the angle that presses and releases it. Never press P or S. Ask the user which remote button is forward / back / left / right.
Pass: each servo presses its button and releases it; the car reacts to the remote; stalled servo current stays under the buck rating (3 A, assumed).

## Block 5 - GY-521 gyro (after Block 2 passes)
Wires: VCC -> 3V3, GND -> GND, SDA -> GPIO18, SCL -> GPIO19 (same I2C bus as the PCA9685). Pass: scan shows 0x68. A Stage 2 sketch then reads the gyro Z rate; at rest it should be near 0 deg/s.

## Block 8 - everything together
Only after the Stage 2 firmware (the other chat, not written yet) passes its tests. Order: sensors only, then servos with the car lifted, then floor tests at low speed with the e-stop in hand.

=====================================================================
PART D - SHORT STARTER MESSAGE (paste third)
=====================================================================
"I am at Block 4, front HC-SR04. Give me the wire table, the multimeter checks, and the image prompt. I will report numbers."
