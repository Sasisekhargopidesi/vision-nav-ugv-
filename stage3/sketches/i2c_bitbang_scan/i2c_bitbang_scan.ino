// Stage 3 diagnostic: software ("bit-bang") I2C scan on GPIO18 (SDA) / GPIO19 (SCL).
// No Wire library and no ESP32 I2C hardware: each line is pulled low by the ESP32 or released
// (INPUT) so the device's pull-up makes it high. If a device acknowledges, the address prints.
// Board "ESP32 Dev Module", Serial Monitor 115200. Repeats every 4 s. Needs the device's own pull-ups (GY-521 and PCA9685 have them).
// Primary bus: GPIO18 = SDA, GPIO19 = SCL. Optional alternate pair: GPIO21 = SDA, GPIO22 = SCL; disconnect the Front/Left HC-SR04 TRIG wires before using that pair.
static const int SDA_PIN = 18;
static const int SCL_PIN = 19;
static const int HALF = 5;                       // microseconds per half clock (~100 kHz)

bool usePullup = false;                          // false: rely on the device's own pull-ups; true: also enable the ESP32's weak internal ones
void sdaLow()  { pinMode(SDA_PIN, OUTPUT); digitalWrite(SDA_PIN, LOW); }
void sdaHigh() { pinMode(SDA_PIN, usePullup ? INPUT_PULLUP : INPUT); }   // released: pulled up
void sclLow()  { pinMode(SCL_PIN, OUTPUT); digitalWrite(SCL_PIN, LOW); }
void sclHigh() {                                  // released, wait for clock stretching up to 1 ms
  pinMode(SCL_PIN, usePullup ? INPUT_PULLUP : INPUT);
  uint32_t t = micros();
  while (!digitalRead(SCL_PIN) && micros() - t < 1000) {}
}

void startCond() { sdaHigh(); sclHigh(); delayMicroseconds(HALF); sdaLow(); delayMicroseconds(HALF); sclLow(); }
void stopCond()  { sdaLow(); delayMicroseconds(HALF); sclHigh(); delayMicroseconds(HALF); sdaHigh(); delayMicroseconds(HALF); }

bool writeByteGetAck(uint8_t b) {
  for (int i = 7; i >= 0; i--) {
    if (b & (1 << i)) sdaHigh(); else sdaLow();
    delayMicroseconds(HALF); sclHigh(); delayMicroseconds(HALF); sclLow();
  }
  sdaHigh();                                      // release SDA for the ACK bit
  delayMicroseconds(HALF); sclHigh(); delayMicroseconds(HALF);
  bool ack = !digitalRead(SDA_PIN);               // device pulls SDA low to acknowledge
  sclLow();
  return ack;
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.printf("\n=== bit-bang I2C scan v4 (no Wire library, two scans per cycle) SDA=GPIO%d SCL=GPIO%d ===\n", SDA_PIN, SCL_PIN);
}

void scanOnce(bool pullup) {
  usePullup = pullup;
  sdaHigh(); sclHigh(); delay(2);
  int sda0 = digitalRead(SDA_PIN), scl0 = digitalRead(SCL_PIN);
  String list = "";
  int n = 0;
  for (uint8_t a = 1; a < 127; a++) {
    startCond();
    bool ack = writeByteGetAck((uint8_t)(a << 1));   // address + write bit
    stopCond();
    if (ack) { n++; if (n <= 12) { char b[8]; snprintf(b, sizeof b, "0x%02X ", a); list += b; } }
  }
  // One compact line per scan so the Serial Monitor window cannot cut it off.
  Serial.printf("SCAN %s | idle SDA=%d SCL=%d | ACK count=%d | first: %s%s\n",
                pullup ? "with ESP32 pull-ups   " : "device pull-ups only", sda0, scl0, n, list.c_str(),
                n > 12 ? "..." : "");
}

void loop() {
  scanOnce(false);
  scanOnce(true);
  Serial.println("(count over 20 = false ACKs: SDA reads low when released)");
  delay(3000);
}
