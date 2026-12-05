# Stage 3 - pin table and wiring (DRAFT v2, 23 Nov 2026)

Status: revised pin assignment per user request. I2C is now SDA GPIO18 / SCL GPIO19; Front and Left HC-SR04 TRIG move to GPIO21 / GPIO22. The physical rewiring and I2C scan on the new pins still need confirmation. Earlier measurements used the previous pin map. Firmware does not exist yet (D:\autonomus project\firmware\ is missing),
so this table is the reference Stage 2 firmware must match.

Assumptions: cells are PROTECTED (assumed, by user decision; not verified from the photo). ESP32 board is a 38-pin ESP32-WROOM-32
DevKit (to verify: NOT a WROVER or S3 - GPIO16/17 are PSRAM pins on a WROVER). ESP32 stays on the laptop USB cable.

## 1. Pin table (ESP32 GPIO numbers)

| Function | GPIO | Dir | Notes |
|---|---|---|---|
| I2C SDA | 18 | io | PCA9685 (0x40) + MPU-6050 (0x68). 3.3 V logic |
| I2C SCL | 19 | out | same bus |
| GPS RX2 (GPS TX -> ESP32) | 16 | in | UART2, 9600 baud default |
| GPS TX2 (ESP32 -> GPS RX) | 17 | out | only needed to change GPS settings |
| TRIG front | 21 | out | 3.3 V trigger is accepted by HC-SR04 |
| TRIG left | 22 | out | |
| TRIG right | 23 | out | |
| TRIG back | 25 | out | |
| ECHO front | 34 | in | input-only pin; via 1k/2k divider |
| ECHO left | 35 | in | input-only; via divider |
| ECHO right | 32 | in | via divider |
| ECHO back | 33 | in | via divider |
| Hall sensor | 27 | in | interrupt, internal pull-up on; module powered from 3.3 V |
| 5 V rail sense | 39 | in | input-only; 1k/2k divider from buck output (5 V -> 3.33 V). Low = e-stop pressed / no rail |
| Status LED | 26 | out | GPIO26 -> 1k -> LED anode, cathode -> GND |
| Battery monitor (optional, RESERVED) | 36 | in | 4k top / 1k bottom (ratio 1/5): 8.4 V -> 1.68 V |
| PCA9685 OE (optional, RESERVED) | 13 | out | extra hardware disable of all servo outputs |
| Limit-switch loop (RESERVED) | 14 | in | 2 NC switches in series, internal pull-up |
| Wireless e-stop input (RESERVED) | 4 | in | later |

Not used on purpose: 0, 2, 12, 15, 5 (strapping), 6-11 (flash), 1 and 3 (USB serial).
No ESP32 VIN / 5V pin connection (board stays on USB).

## 2. Power chain

    Battery+ (red) -> 5 A fuse -> E-STOP (NC) -> LM2596 IN+
    Battery- (black) ---------------------------> LM2596 IN-
    LM2596 OUT+ (set to 5.0 V, no load) -> C1 1000uF (at buck) -> 5 V bus (orange)
    LM2596 OUT- -> GND bus (black)

5 V bus feeds: PCA9685 V+ terminal (with C2 1000uF across V+/GND), HC-SR04 VCC x4, rail-sense divider.
3.3 V from ESP32 3V3 pin feeds: PCA9685 VCC (logic), GY-521 VCC, Hall VCC, GPS VCC (check the board marking).
GND bus joins: buck OUT-, ESP32 GND (also USB ground), PCA9685 GND, HC-SR04 GND x4, GY-521, Hall, GPS, divider bottoms.
Capacitors: stripe = negative leg; 16 V rating.

## 3. Wire-by-wire (signals)

| From | To |
|---|---|
| ESP32 18 | PCA9685 SDA, GY-521 SDA |
| ESP32 19 | PCA9685 SCL, GY-521 SCL |
| PCA9685 channels 0-3 | servos (assign Forward/Back/Left/Right when button map is confirmed) |
| ESP32 16 | GPS TX |
| ESP32 17 | GPS RX |
| ESP32 21/22/23/25 | HC-SR04 TRIG front/left/right/back |
| HC-SR04 ECHO x4 | 1k -> node -> 2k -> GND; node -> ESP32 34/35/32/33 (front/left/right/back) |
| Hall OUT | ESP32 27 |
| Buck OUT+ (after e-stop) | 1k -> node -> 2k -> GND; node -> ESP32 39 |
| ESP32 26 | 1k -> LED anode; LED cathode -> GND |

Colour code: red 7.4 V battery, orange 5 V, black GND, yellow SCL/signals, green SDA, white TRIG, blue ECHO.
