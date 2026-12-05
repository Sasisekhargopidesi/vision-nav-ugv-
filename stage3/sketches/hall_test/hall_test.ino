// Stage 3, Block 6: Hall sensor module test. Board "ESP32 Dev Module", Serial Monitor 115200. v1
// Hall OUT -> GPIO27. Module VCC -> 3V3 (ESP32 3V3 pin), GND -> GND. Nothing else is driven.
// Move a magnet past the sensor: the state changes and the pulse count goes up.
// Most modules pull OUT low when a magnet is near (state 0). If yours is the other way round, the count still works.
static const int HALL = 27;
volatile uint32_t pulses = 0;

void IRAM_ATTR onEdge() { pulses++; }

void setup() {
  Serial.begin(115200);
  pinMode(HALL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(HALL), onEdge, FALLING);
  delay(500);
  Serial.println("\n=== hall_test v1: OUT=GPIO27 ===");
}

void loop() {
  static uint32_t last = 0;
  uint32_t p = pulses;
  Serial.printf("state=%d  pulses=%lu  (+%lu)\n", digitalRead(HALL), (unsigned long)p, (unsigned long)(p - last));
  last = p;
  delay(300);
}
