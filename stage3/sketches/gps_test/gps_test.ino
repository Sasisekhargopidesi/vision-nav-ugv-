// Stage 3, Block 7: GPS (NEO-M8N) raw test. Board "ESP32 Dev Module", Serial Monitor 115200. v1
// GPS TX -> ESP32 GPIO16 (RX2). GPS RX -> ESP32 GPIO17 (TX2). VCC and GND as marked on the GPS board (3V3 unless the board says 5V).
// Prints every character the GPS sends (NMEA text starting with $GP / $GN) plus a status line every 3 s.
// Text appearing = wiring and baud OK. A fix needs the GPS outdoors with a clear sky (first fix can take several minutes).
static const int RX2 = 16;
static const int TX2 = 17;
uint32_t bytesSeen = 0;
uint32_t lines = 0;

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, RX2, TX2);
  delay(500);
  Serial.println("\n=== gps_test v1: GPS TX -> GPIO16, GPS RX <- GPIO17, 9600 baud ===");
}

void loop() {
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    bytesSeen++;
    if (c == '\n') lines++;
    Serial.write(c);
  }
  static uint32_t t = 0;
  if (millis() - t > 3000) {
    t = millis();
    Serial.printf("\n[status] bytes=%lu lines=%lu %s\n", (unsigned long)bytesSeen, (unsigned long)lines,
                  bytesSeen == 0 ? "NO DATA: check GPS TX -> GPIO16, power, GND" : "data arriving");
  }
}
