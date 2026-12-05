// Stage 3, Block 2 bring-up: I2C scan + PCA9685 servo test (no library, only Wire).
// Board: "ESP32 Dev Module". Serial Monitor: 115200 baud, line ending "Newline".
// Pins: SDA = GPIO18, SCL = GPIO19 (matches stage3/pins_and_wiring.md).
// Safety: at boot ALL PCA9685 outputs are OFF (no pulses). Nothing moves until you send a command.
// Commands:  p <ch> <us>   set servo channel 0..3 to a pulse width in microseconds (600..2400)
//            o             all outputs off (servos go limp)
//            s             re-scan the I2C bus
//            h             help
#include <Wire.h>

static const uint8_t PIN_SDA = 18;
static const uint8_t PIN_SCL = 19;
static const uint8_t PCA_ADDR = 0x40;
static const uint8_t REG_MODE1 = 0x00, REG_MODE2 = 0x01, REG_PRESCALE = 0xFE, REG_LED0 = 0x06, REG_ALL_OFF_H = 0xFD;
static const int US_MIN = 600, US_MAX = 2400;   // hard clamp; SG90 is usually fine in 1000..2000 first
bool pcaOk = false;

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

void scan() {
  Serial.println("I2C scan:");
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found 0x%02X%s\n", a, a == 0x40 ? "  (PCA9685)" : a == 0x68 ? "  (MPU-6050)" : a == 0x70 ? "  (PCA9685 all-call)" : "");
      n++;
    }
  }
  if (n == 0) Serial.println("  nothing found - check SDA/SCL wires and 3.3 V on PCA9685 VCC");
  pcaOk = false;
  Wire.beginTransmission(PCA_ADDR);
  pcaOk = (Wire.endTransmission() == 0);
}

void allOff() { if (pcaOk) writeReg(PCA_ADDR, REG_ALL_OFF_H, 0x10); }   // ALL_LED_OFF_H bit4 = full off

void pcaInit() {
  if (!pcaOk) return;
  writeReg(PCA_ADDR, REG_MODE1, 0x10);        // sleep
  writeReg(PCA_ADDR, REG_PRESCALE, 121);      // ~50 Hz (25 MHz / (4096*50) - 1), approx, internal oscillator
  writeReg(PCA_ADDR, REG_MODE1, 0x20);        // wake, auto-increment
  delay(5);
  writeReg(PCA_ADDR, REG_MODE1, 0xA0);        // restart + auto-increment
  writeReg(PCA_ADDR, REG_MODE2, 0x04);        // totem-pole outputs
  allOff();
}

void setPulse(int ch, int us) {
  if (!pcaOk) { Serial.println("PCA9685 not found; run 's' after fixing wiring"); return; }
  if (ch < 0 || ch > 3) { Serial.println("channel must be 0..3"); return; }
  if (us < US_MIN || us > US_MAX) { Serial.printf("us must be %d..%d\n", US_MIN, US_MAX); return; }
  uint16_t off = (uint16_t)(us * 4096UL * 50UL / 1000000UL + 0.5);   // counts per 20 ms frame
  uint8_t base = REG_LED0 + 4 * ch;
  Wire.beginTransmission(PCA_ADDR);
  Wire.write(base); Wire.write(0); Wire.write(0); Wire.write(off & 0xFF); Wire.write(off >> 8);
  bool ok = (Wire.endTransmission() == 0);
  Serial.printf("ch %d -> %d us (count %u) %s\n", ch, us, off, ok ? "ok" : "I2C ERROR");
}

void help() {
  Serial.println("Commands: p <ch> <us> | o | s | h   (outputs are OFF at boot)");
}

void setup() {
  Serial.begin(115200);
  delay(300);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Serial.println("\nPCA9685 servo test - outputs OFF");
  scan();
  pcaInit();
  help();
}

void loop() {
  static String line;
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      line.trim();
      if (line.length()) {
        int ch, us;
        if (line == "o") { allOff(); Serial.println("all outputs off"); }
        else if (line == "s") { scan(); pcaInit(); }
        else if (line == "h") help();
        else if (sscanf(line.c_str(), "p %d %d", &ch, &us) == 2) setPulse(ch, us);
        else Serial.println("?  (h for help)");
      }
      line = "";
    } else if (line.length() < 40) line += c;
  }
}
