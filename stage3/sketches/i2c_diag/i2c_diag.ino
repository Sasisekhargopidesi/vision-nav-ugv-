// Stage 3 diagnostic: why does the I2C scan find nothing?
// Board "ESP32 Dev Module", Serial Monitor 115200. Repeats every 4 s. No outputs are driven except I2C.
#include <Wire.h>

void levels() {
  pinMode(18, INPUT); pinMode(19, INPUT);
  delay(5);
  Serial.printf("Idle levels (should both be 1): GPIO18=%d GPIO19=%d\n", digitalRead(18), digitalRead(19));
  if (!digitalRead(18)) Serial.println("  GPIO18 is LOW: SDA stuck low (short, wrong pin, or faulty device)");
  if (!digitalRead(19)) Serial.println("  GPIO19 is LOW: SCL stuck low (short, wrong pin, or faulty device)");
}

// If a device is stuck holding SDA low, clocking SCL up to 9 times lets it finish its byte and release SDA.
void busClear() {
  Wire.end();
  pinMode(18, INPUT);
  pinMode(19, OUTPUT);
  for (int i = 0; i < 9 && !digitalRead(18); i++) {
    digitalWrite(19, LOW);  delayMicroseconds(10);
    digitalWrite(19, HIGH); delayMicroseconds(10);
  }
  pinMode(19, INPUT);
  delay(2);
  Serial.printf("After bus clear: GPIO18=%d GPIO19=%d\n", digitalRead(18), digitalRead(19));
}

int scanOnce(int sda, int scl, uint32_t hz) {
  Wire.end();
  Wire.begin(sda, scl);
  Wire.setClock(hz);
  int n = 0;
  Serial.printf("SDA=%d SCL=%d %lu Hz: ", sda, scl, (unsigned long)hz);
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) { Serial.printf("0x%02X ", a); n++; }
  }
  Serial.println(n ? "" : "nothing");
  return n;
}

void setup() { Serial.begin(115200); delay(500); Serial.println("\n=== I2C diagnostic ==="); }

void loop() {
  levels();
  if (!digitalRead(18)) busClear();
  int total = 0;
  total += scanOnce(18, 19, 100000); levels();
  total += scanOnce(18, 19, 10000);  levels();
  total += scanOnce(19, 18, 100000); levels();   // SDA/SCL swapped
  total += scanOnce(19, 18, 10000);  levels();
  Serial.println(total ? "-> something answered; note which line above" : "-> nothing answered in any combination");
  delay(4000);
}
