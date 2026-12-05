// Stage 3, Block 4: one HC-SR04 (FRONT sensor). Board "ESP32 Dev Module", Serial Monitor 115200. v1
// TRIG = GPIO21 (output), ECHO = GPIO34 (input-only) through the divider: ECHO -> 1k -> node -> GPIO34, node -> 2k -> GND.
// HC-SR04 VCC = 5 V, GND = ESP32 GND. Prints a distance every 250 ms. No servos, nothing else driven.
static const int TRIG = 21;
static const int ECHO = 34;

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  delay(500);
  Serial.println("\n=== hc_sr04_test v1: front sensor, TRIG=GPIO21 ECHO=GPIO34 ===");
}

void loop() {
  digitalWrite(TRIG, LOW);  delayMicroseconds(2);
  digitalWrite(TRIG, HIGH); delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
  unsigned long us = pulseIn(ECHO, HIGH, 30000UL);     // 30 ms timeout (about 5 m)
  if (us == 0) Serial.println("no echo (nothing in range, or wiring problem)");
  else Serial.printf("front: %.1f cm  (echo %lu us)\n", us * 0.0343f / 2.0f, us);
  delay(250);
}
