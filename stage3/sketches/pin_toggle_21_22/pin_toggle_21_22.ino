// Stage 3 diagnostic: does the signal on GPIO21 / GPIO22 really reach the device header through the jumpers?
// Board "ESP32 Dev Module", Serial Monitor 115200. Uses ONLY GPIO21 and GPIO22, as slow push-pull outputs (3.3 V).
// Measure with the multimeter (DC volts) between the DEVICE's SDA / SCL pin and GND while this runs.
void setup() {
  Serial.begin(115200);
  pinMode(21, OUTPUT);
  pinMode(22, OUTPUT);
  Serial.println("\nPin toggle test: GPIO21 and GPIO22, alternating every 5 s");
}

void loop() {
  digitalWrite(21, HIGH); digitalWrite(22, LOW);
  Serial.println("Phase A: GPIO21 HIGH (3.3 V), GPIO22 LOW (0 V)");
  delay(5000);
  digitalWrite(21, LOW); digitalWrite(22, HIGH);
  Serial.println("Phase B: GPIO21 LOW (0 V), GPIO22 HIGH (3.3 V)");
  delay(5000);
}
