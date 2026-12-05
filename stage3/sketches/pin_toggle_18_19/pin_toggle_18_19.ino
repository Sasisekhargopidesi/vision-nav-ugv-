// Stage 3 diagnostic: does the signal on GPIO18 / GPIO19 really reach the device header through the jumpers?
// Board "ESP32 Dev Module", Serial Monitor 115200. Uses ONLY GPIO18 and GPIO19, as slow push-pull outputs (3.3 V).
// Measure with the multimeter (DC volts) between the DEVICE's SDA / SCL pin and GND while this runs.
void setup() {
  Serial.begin(115200);
  pinMode(18, OUTPUT);
  pinMode(19, OUTPUT);
  Serial.println("\nPin toggle test: GPIO18 and GPIO19, alternating every 5 s");
}

void loop() {
  digitalWrite(18, HIGH); digitalWrite(19, LOW);
  Serial.println("Phase A: GPIO18 HIGH (3.3 V), GPIO19 LOW (0 V)");
  delay(5000);
  digitalWrite(18, LOW); digitalWrite(19, HIGH);
  Serial.println("Phase B: GPIO18 LOW (0 V), GPIO19 HIGH (3.3 V)");
  delay(5000);
}
