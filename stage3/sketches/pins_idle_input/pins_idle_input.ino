// Stage 3 diagnostic: leave GPIO18 and GPIO19 as plain high-impedance inputs (no pull-ups, nothing driven).
// With the device connected, its own pull-ups should make both lines read about 3.3 V on a multimeter at the ESP32 pins.
// Board "ESP32 Dev Module", Serial Monitor 115200. v1
void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(18, INPUT);
  pinMode(19, INPUT);
  Serial.println("\n=== pins_idle_input v1: GPIO18 / GPIO19 are inputs, nothing is driven ===");
}

void loop() {
  Serial.printf("GPIO18=%d GPIO19=%d\n", digitalRead(18), digitalRead(19));
  delay(1000);
}
