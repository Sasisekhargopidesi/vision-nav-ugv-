// Vehicle ESP32 firmware v0 (C++ port of vedio processing/control/firmware_model.py, the specification).
// Board "ESP32 Dev Module", Serial 115200. The laptop talks to it over USB with the protocol in control/protocol.py.
//
// What it does (same rules as the Python model):
//   * boots DISARMED, every servo output OFF. ARM needs: gyro calibrated, no fault, rail present, PCA9685 found.
//   * D / M commands only while ARMED, newer sequence numbers only, valid for min(TTL, 0.5 s watchdog).
//   * ultrasonic veto per direction (median of 3, hysteresis, unknown / stale / stuck => blocked).
//   * never left+right, never forward+back, pause after a direction reversal, steer only while forward.
//   * Hall check: forward pressed but no wheel pulse for 1 s => FAULT (latched until DISARM).
//   * gyro bias calibration at boot, yaw integrated at 100 Hz, clockwise positive.
//   * telemetry T at 20 Hz, GPS G at 1 Hz.
// Every number marked "assumed" is an invented starting value, not measured on this car.
//
// PINS follow stage3/pins_and_wiring.md v2 (23 Nov 2026). If you rewire, change ONLY this block.
#include <Wire.h>

static const int PIN_SDA = 18, PIN_SCL = 19;            // I2C: PCA9685 (0x40) + MPU-6050 (0x68)
static const int PIN_GPS_RX = 16, PIN_GPS_TX = 17;      // UART2: GPS TX -> GPIO16, GPS RX <- GPIO17
static const int TRIG_PIN[4] = {21, 22, 23, 25};        // front, left, right, back
static const int ECHO_PIN[4] = {34, 35, 32, 33};        // input-only pins, through the 1k/2k dividers
static const int PIN_HALL = 27;
static const int PIN_RAIL = 39;                         // 5 V rail sense (divider); LOW = e-stop pressed / no rail
static const int PIN_LED = 26;

// ---- build switches
#define HALL_REQUIRED 1        // 0 = bench without a Hall sensor (no Hall fault)
#define REQUIRE_RAIL_SENSE 1   // 0 = ignore GPIO39 (bench on USB only, buck off). NEVER 0 on the car.

// ---- servos: button order is forward, back, left, right. ASSUMED mapping and angles: calibrate in Block 3B.
static const int SERVO_CH[4]   = {0, 1, 2, 3};
static const int RELEASE_US[4] = {1500, 1500, 1500, 1500};   // assumed
static const int PRESS_US[4]   = {1800, 1800, 1800, 1800};   // assumed
static const int US_MIN = 600, US_MAX = 2400;                // hard clamp

// ---- parameters (see FwParams in firmware_model.py)
static const uint32_t WATCHDOG_MS = 500;
static const uint32_t TELEMETRY_MS = 50, GPS_MS = 1000, GPS_FRESH_MS = 2000;
static const uint32_t MANUAL_TTL_MS = 400;                   // assumed
static const int FRONT_STOP_CM = 100, SIDE_STOP_CM = 30, BACK_STOP_CM = 50, HYST_CM = 10;   // assumed
static const uint32_t US_STALE_MS = 500;                     // assumed
static const int US_FAULT_RUN = 2, US_STUCK_READINGS = 20;   // assumed
static const uint32_t STEER_REVERSE_PAUSE_MS = 100, DRIVE_REVERSE_PAUSE_MS = 300;
static const uint32_t HALL_TIMEOUT_MS = 1000, STILL_MS = 500, SPEED_WINDOW_MS = 500;
static const float MM_PER_PULSE = 104.7f;                    // assumed: 20 cm wheel, 6 magnets (wheel radius not given yet)
static const float GYRO_SIGN = -1.0f;                        // MPU-6050 Z up is counter-clockwise positive
static const float GYRO_SCALE = 1.0f;                        // fix after the 90 degree bench turn test
static const int CAL_SAMPLES = 100;
static const float CAL_MAX_RANGE_DPS = 3.0f, CAL_MAX_BIAS_DPS = 20.0f;
static const int GYRO_DROPOUT_SAMPLES = 5, GYRO_IMPLAUSIBLE_SAMPLES = 3, GYRO_STUCK_SAMPLES = 100;
static const float GYRO_MAX_PLAUSIBLE_DPS = 150.0f;
static const float STEER_ON_DEG = 6.0f, STEER_OFF_DEG = 2.0f;   // assumed heading dead-band (placeholder controller)
static const uint32_t ECHO_START_TIMEOUT_US = 3000, ECHO_MAX_US = 12000;   // 12 ms is about 2 m

static const int US_FAR = 999, US_FAULT = -1;
static const int VETO_FRONT = 1, VETO_LEFT = 2, VETO_RIGHT = 4, VETO_BACK = 8, VETO_HALL = 16, VETO_ESTOP = 32, VETO_GYRO = 64;
enum { FRONT = 0, LEFT = 1, RIGHT = 2, BACK = 3 };
enum { FAULT_NONE = 0, FAULT_HALL = 1, FAULT_GYRO = 2 };

struct Buttons { bool f = false, b = false, l = false, r = false; };
struct Msg { char type = 0; int seq = 0; long hdg = 0; int spd = 0, ttl = 0; char dir = 'S'; };   // decoded laptop command

// ======================================================================= servos (PCA9685, no library)
static const uint8_t PCA_ADDR = 0x40, MPU_ADDR = 0x68;
bool pcaOk = false, mpuOk = false;
bool servoApplied[4] = {false, false, false, false};
bool servoOutputsOn = false;

bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr); Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}

void servoSetPulse(int ch, int us) {
  if (!pcaOk) return;
  if (us < US_MIN) us = US_MIN;
  if (us > US_MAX) us = US_MAX;
  uint16_t off = (uint16_t)(us * 0.2048f + 0.5f);   // counts of a 20 ms frame (4096 counts)
  Wire.beginTransmission(PCA_ADDR);
  Wire.write((uint8_t)(0x06 + 4 * ch));
  Wire.write((uint8_t)0); Wire.write((uint8_t)0); Wire.write((uint8_t)(off & 0xFF)); Wire.write((uint8_t)(off >> 8));
  Wire.endTransmission();
}

void servosOff() {                                   // all outputs off: servos go limp
  if (pcaOk) writeReg(PCA_ADDR, 0xFD, 0x10);
  for (int i = 0; i < 4; i++) servoApplied[i] = false;
  servoOutputsOn = false;
}

void servosRelease() {                               // armed, nothing pressed: hold every horn at its release position
  for (int i = 0; i < 4; i++) { servoSetPulse(SERVO_CH[i], RELEASE_US[i]); servoApplied[i] = false; }
  servoOutputsOn = true;
}

void servosApply(const Buttons& b) {
  if (!servoOutputsOn) return;
  bool want[4] = {b.f, b.b, b.l, b.r};
  for (int i = 0; i < 4; i++) {
    if (want[i] != servoApplied[i]) {
      servoSetPulse(SERVO_CH[i], want[i] ? PRESS_US[i] : RELEASE_US[i]);
      servoApplied[i] = want[i];
    }
  }
}

void pcaInit() {
  Wire.beginTransmission(PCA_ADDR);
  pcaOk = (Wire.endTransmission() == 0);
  if (!pcaOk) return;
  writeReg(PCA_ADDR, 0x00, 0x10);      // sleep
  writeReg(PCA_ADDR, 0xFE, 121);       // ~50 Hz
  writeReg(PCA_ADDR, 0x00, 0x20);      // wake, auto-increment
  delay(5);
  writeReg(PCA_ADDR, 0x00, 0xA0);      // restart + auto-increment
  writeReg(PCA_ADDR, 0x01, 0x04);      // totem-pole outputs
  servosOff();
}

// ======================================================================= MPU-6050 (gyro Z, no library)
void mpuInit() {
  Wire.beginTransmission(MPU_ADDR);
  mpuOk = (Wire.endTransmission() == 0);
  if (!mpuOk) return;
  writeReg(MPU_ADDR, 0x6B, 0x00);      // wake
  writeReg(MPU_ADDR, 0x1A, 0x03);      // low-pass 44 Hz
  writeReg(MPU_ADDR, 0x1B, 0x00);      // +-250 deg/s, 131 LSB per deg/s
}

bool readGyroZ(float& dps) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write((uint8_t)0x47);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((int)MPU_ADDR, 2) != 2) return false;
  int16_t raw = (int16_t)((Wire.read() << 8) | Wire.read());
  dps = raw / 131.0f;
  return true;
}

// ======================================================================= Hall (interrupt)
volatile uint32_t hallCount = 0;
volatile uint32_t hallLastUs = 0;
void IRAM_ATTR hallIsr() {
  uint32_t t = micros();
  if (t - hallLastUs > 1000) { hallCount = hallCount + 1; hallLastUs = t; }   // 1 ms debounce
}

// ======================================================================= ultrasonic
int measureCm(int idx) {
  int trig = TRIG_PIN[idx], echo = ECHO_PIN[idx];
  digitalWrite(trig, LOW); delayMicroseconds(2);
  digitalWrite(trig, HIGH); delayMicroseconds(10);
  digitalWrite(trig, LOW);
  uint32_t t0 = micros();
  while (!digitalRead(echo)) { if (micros() - t0 > ECHO_START_TIMEOUT_US) return US_FAULT; }   // never rose: no module
  uint32_t t1 = micros();
  while (digitalRead(echo)) { if (micros() - t1 > ECHO_MAX_US) return US_FAR; }                 // nothing in range
  return (int)((micros() - t1) / 58);
}

struct Us {
  int vals[3] = {0, 0, 0};
  uint8_t n = 0;
  bool haveLast = false;
  uint32_t lastMs = 0;
  int faultRun = 0, sameRun = 0, lastRaw = 0;
  bool haveRaw = false, stuck = false, veto = true, fault = true;
  int filtered = -2;

  void push(uint32_t now, int r) {
    lastMs = now; haveLast = true;
    if (r == US_FAULT) { faultRun++; return; }
    faultRun = 0;
    if (n == 3) { vals[0] = vals[1]; vals[1] = vals[2]; vals[2] = r; }
    else vals[n++] = r;
    sameRun = (haveRaw && r == lastRaw && r != US_FAR) ? sameRun + 1 : 0;
    lastRaw = r; haveRaw = true;
  }
  void evaluate(uint32_t now, int stopCm, bool stuckCheck) {
    bool stale = !haveLast || (now - lastMs) > US_STALE_MS;
    if (stuckCheck && sameRun >= US_STUCK_READINGS) stuck = true;
    else if (sameRun == 0) stuck = false;
    fault = stale || faultRun >= US_FAULT_RUN || stuck || n == 0;
    if (n) {
      int a[3]; for (int i = 0; i < n; i++) a[i] = vals[i];
      for (int i = 1; i < n; i++) for (int j = i; j > 0 && a[j - 1] > a[j]; j--) { int t = a[j]; a[j] = a[j - 1]; a[j - 1] = t; }
      filtered = a[n / 2];
    } else filtered = -2;
    if (fault || filtered == -2) veto = true;
    else if (veto) { if (filtered >= stopCm + HYST_CM) veto = false; }
    else if (filtered < stopCm) veto = true;
  }
  int shown() const { return (fault || filtered == -2) ? -1 : (filtered > 999 ? 999 : filtered); }
};
Us us[4];
bool usNew[4] = {false, false, false, false};
int usVal[4] = {0, 0, 0, 0};
int usIndex = 0;
uint32_t lastUsMs = 0;

// ======================================================================= GPS (NMEA GGA + RMC, no library)
struct GpsSample { int fix = 0, sats = 0, hdop = 9999; int32_t lat = 0, lon = 0; int cog = -1; int32_t sog = 0; };
GpsSample gps;
uint32_t gpsRxMs = 0;
bool gpsEver = false;
char gpsBuf[110];
int gpsLen = 0;

int splitFields(char* s, char** f, int maxf) {       // keeps empty fields, unlike strtok
  int n = 0; f[n++] = s;
  for (char* p = s; *p && n < maxf; p++) if (*p == ',') { *p = 0; f[n++] = p + 1; }
  return n;
}
int32_t nmeaToE7(const char* v, const char* hemi) {
  if (!*v) return 0;
  double x = atof(v);
  int deg = (int)(x / 100.0);
  double mins = x - deg * 100.0;
  double e7 = deg * 1e7 + mins * 1e7 / 60.0 + 0.5;
  int32_t r = (int32_t)e7;
  return (*hemi == 'S' || *hemi == 'W') ? -r : r;
}
void gpsLine(char* line) {                            // line like "$GNGGA,...*HH"
  if (line[0] != '$') return;
  char* star = strchr(line, '*');
  if (!star || strlen(star) < 3) return;
  uint8_t cs = 0;
  for (char* p = line + 1; p < star; p++) cs ^= (uint8_t)*p;
  if (cs != (uint8_t)strtol(star + 1, NULL, 16)) return;
  *star = 0;
  char* f[20];
  int n = splitFields(line + 1, f, 20);
  if (strlen(f[0]) < 5) return;
  const char* kind = f[0] + 2;                        // skip the talker (GP / GN / GL ...)
  if (!strncmp(kind, "GGA", 3) && n >= 9) {
    int q = atoi(f[6]);
    gps.fix = q < 0 ? 0 : (q > 5 ? 5 : q);
    gps.sats = atoi(f[7]);
    gps.hdop = *f[8] ? (int)(atof(f[8]) * 100.0 + 0.5) : 9999;
    if (gps.fix > 0) { gps.lat = nmeaToE7(f[2], f[3]); gps.lon = nmeaToE7(f[4], f[5]); }
    else { gps.lat = 0; gps.lon = 0; }
    gpsRxMs = millis(); gpsEver = true;
  } else if (!strncmp(kind, "RMC", 3) && n >= 9) {
    bool valid = (*f[2] == 'A');
    gps.sog = (valid && *f[7]) ? (int32_t)(atof(f[7]) * 514.444 + 0.5) : 0;      // knots -> mm/s
    gps.cog = (valid && *f[8]) ? (int)(atof(f[8]) * 10.0 + 0.5) % 3600 : -1;      // degrees -> 0.1 deg
    gpsRxMs = millis(); gpsEver = true;
  }
}
void gpsPoll() {
  while (Serial2.available()) {
    char c = (char)Serial2.read();
    if (c == '\n' || c == '\r') { if (gpsLen) { gpsBuf[gpsLen] = 0; gpsLine(gpsBuf); } gpsLen = 0; }
    else if (gpsLen < (int)sizeof(gpsBuf) - 1) gpsBuf[gpsLen++] = c;
    else gpsLen = 0;                                  // overlong: drop
  }
}

// ======================================================================= protocol
bool parseInt(const char* s, long long lo, long long hi, long long& out) {
  const char* p = s; bool neg = false;
  if (*p == '-') { neg = true; p++; }
  int digits = 0; long long v = 0;
  while (*p >= '0' && *p <= '9') { v = v * 10 + (*p - '0'); p++; digits++; if (digits > 12) return false; }
  if (*p || digits == 0) return false;
  if (neg) v = -v;
  if (v < lo || v > hi) return false;
  out = v; return true;
}

bool decodeLine(char* line, int len, Msg& m) {
  if (len > 120 || len < 4 || line[len - 3] != '*') return false;
  char h1 = line[len - 2], h2 = line[len - 1];
  auto hexv = [](char c) -> int { return (c >= '0' && c <= '9') ? c - '0' : ((c >= 'A' && c <= 'F') ? c - 'A' + 10 : -1); };
  if (hexv(h1) < 0 || hexv(h2) < 0) return false;
  int plen = len - 3;
  uint8_t cs = 0;
  for (int i = 0; i < plen; i++) {
    char c = line[i];
    if (c < 32 || c >= 127 || c == '*') return false;
    cs ^= (uint8_t)c;
  }
  if (cs != (uint8_t)(hexv(h1) * 16 + hexv(h2))) return false;
  line[plen] = 0;
  char* f[8];
  int n = splitFields(line, f, 8);
  long long a, b, c2, d;
  if (!strcmp(f[0], "D") && n == 5) {
    if (!parseInt(f[1], 0, 65535, a) || !parseInt(f[2], -3600000, 3600000, b) ||
        !parseInt(f[3], 0, 100, c2) || !parseInt(f[4], 0, 2000, d)) return false;
    m.type = 'D'; m.seq = (int)a; m.hdg = (long)b; m.spd = (int)c2; m.ttl = (int)d; return true;
  }
  if (!strcmp(f[0], "M") && n == 3) {
    if (!parseInt(f[1], 0, 65535, a)) return false;
    if (strlen(f[2]) != 1 || !strchr("FLRBS", f[2][0])) return false;
    m.type = 'M'; m.seq = (int)a; m.dir = f[2][0]; return true;
  }
  if (n == 1 && !strcmp(f[0], "S")) { m.type = 'S'; return true; }
  if (n == 1 && !strcmp(f[0], "ARM")) { m.type = 'A'; return true; }
  if (n == 1 && !strcmp(f[0], "DISARM")) { m.type = 'X'; return true; }
  return false;                                       // telemetry types or anything else: ignore
}

void sendFramed(const char* payload) {
  uint8_t cs = 0;
  for (const char* p = payload; *p; p++) cs ^= (uint8_t)*p;
  Serial.printf("%s*%02X\n", payload, cs);
}

// ======================================================================= state
bool armed = false;
int faultKind = FAULT_NONE;
bool gyroFault = false, calibrated = false, estop = false;
int railLowRun = 0;

// command
bool cmdActive = false; char cmdKind = 'D'; uint32_t cmdExpiry = 0; long cmdHdg = 0; bool cmdGo = false; char cmdDir = 'S';
uint32_t lastCmdMs = 0;
bool seqHave = false; int seqLast = 0;
uint32_t rejectedLines = 0, staleCommands = 0;

// gyro
float yaw = 0, rate = 0, bias = 0;
float calBuf[CAL_SAMPLES]; int calN = 0;
int gyroMissing = 0, gyroImplausible = 0, gyroSame = 0; float gyroLast = 0; bool gyroHaveLast = false;

// hall / odometry
bool hallHave = false; uint32_t hallLast = 0, lastPulseMs = 0;
bool pressSinceValid = false; uint32_t pressSince = 0;
int dirSign = 1; float odoMm = 0; int speedMmS = 0;
uint32_t odoT[64]; float odoV[64]; int odoHead = 0, odoCount = 0;

Buttons buttons;
int64_t releasedAt[4] = {-1000000000LL, -1000000000LL, -1000000000LL, -1000000000LL};   // forward, back, left, right
uint32_t lastStepMs = 0; bool stepStarted = false;
uint32_t nextTel = 0, nextGps = 0, nextTick = 0;
int steerWant = 0;

const char* stateName() {
  if (faultKind) return "FAULT";
  if (!armed) return "DISARMED";
  return (buttons.f || buttons.b) ? "DRIVING" : "IDLE";
}

int vetoMask() {
  int m = 0;
  if (us[FRONT].veto) m |= VETO_FRONT;
  if (us[LEFT].veto) m |= VETO_LEFT;
  if (us[RIGHT].veto) m |= VETO_RIGHT;
  if (us[BACK].veto) m |= VETO_BACK;
  if (faultKind == FAULT_HALL) m |= VETO_HALL;
  if (estop) m |= VETO_ESTOP;
  if (gyroFault || !calibrated) m |= VETO_GYRO;
  return m;
}

void controllerReset() { steerWant = 0; }
int controllerUpdate(long targetTenths, float yawDeg) {   // -1 left, 0 none, +1 right. Placeholder dead-band controller.
  float err = targetTenths / 10.0f - yawDeg;
  err = fmodf(err + 180.0f, 360.0f); if (err < 0) err += 360.0f; err -= 180.0f;
  if (steerWant == 0) { if (err > STEER_ON_DEG) steerWant = 1; else if (err < -STEER_ON_DEG) steerWant = -1; }
  else if (steerWant > 0 && err < STEER_OFF_DEG) steerWant = 0;
  else if (steerWant < 0 && err > -STEER_OFF_DEG) steerWant = 0;
  return steerWant;
}

void setGyroFault() {
  gyroFault = true; rate = 0;
  if (armed && !faultKind) { faultKind = FAULT_GYRO; cmdActive = false; controllerReset(); }
}
void enterFault(int k) { faultKind = k; cmdActive = false; controllerReset(); }

void doDisarm() {
  armed = false; cmdActive = false; controllerReset(); faultKind = FAULT_NONE;
  servosOff();
  if (gyroFault) {                                    // recover: re-calibrate before the next ARM
    gyroFault = false; calibrated = false; calN = 0; gyroMissing = gyroImplausible = gyroSame = 0; gyroHaveLast = false;
    mpuInit();
  }
}
void doArm(uint32_t now) {
  if (estop || faultKind || gyroFault || !calibrated || !pcaOk) return;
  armed = true; seqHave = false; cmdActive = false; controllerReset(); lastCmdMs = now;
  servosRelease();
}

void handleMsg(const Msg& m, uint32_t now) {
  switch (m.type) {
    case 'A': doArm(now); break;
    case 'X': doDisarm(); break;
    case 'S': cmdActive = false; break;
    case 'D': case 'M': {
      if (!armed || faultKind) return;
      if (seqHave) {
        int delta = (m.seq - seqLast) & 0xFFFF;
        if (delta < 1 || delta >= 32768) { staleCommands++; return; }
      }
      seqHave = true; seqLast = m.seq;
      lastCmdMs = now; cmdActive = true; cmdKind = m.type;
      if (m.type == 'D') { cmdExpiry = now + m.ttl; cmdHdg = m.hdg; cmdGo = m.spd > 0; }
      else { cmdExpiry = now + MANUAL_TTL_MS; cmdDir = m.dir; }
      break;
    }
  }
}

char rxBuf[130]; int rxLen = 0; bool rxDiscard = false;
void serialPoll() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n') {
      if (rxDiscard) rxDiscard = false;
      else if (rxLen > 0) {
        if (rxBuf[rxLen - 1] == '\r') rxLen--;
        Msg m;
        if (rxLen > 0) { if (decodeLine(rxBuf, rxLen, m)) handleMsg(m, millis()); else rejectedLines++; }
      }
      rxLen = 0;
    } else if (!rxDiscard) {
      if (rxLen >= 120) { rxDiscard = true; rxLen = 0; }
      else rxBuf[rxLen++] = c;
    }
  }
}

// ======================================================================= one 10 ms tick
void readGyro(float dt) {
  float raw;
  if (!readGyroZ(raw)) {
    if (++gyroMissing >= GYRO_DROPOUT_SAMPLES) setGyroFault();
    return;
  }
  gyroMissing = 0;
  gyroSame = (gyroHaveLast && raw == gyroLast) ? gyroSame + 1 : 0;
  gyroLast = raw; gyroHaveLast = true;
  if (gyroSame >= GYRO_STUCK_SAMPLES) setGyroFault();
  if (gyroFault) return;
  if (!calibrated) {
    bool moved = hallHave && hallCount != hallLast;
    if (moved) { calN = 0; return; }
    calBuf[calN++] = raw;
    if (calN < CAL_SAMPLES) return;
    calN = 0;
    float lo = calBuf[0], hi = calBuf[0], sum = 0;
    for (int i = 0; i < CAL_SAMPLES; i++) { if (calBuf[i] < lo) lo = calBuf[i]; if (calBuf[i] > hi) hi = calBuf[i]; sum += calBuf[i]; }
    if (hi - lo > CAL_MAX_RANGE_DPS) return;          // shaken: measure again
    float mean = sum / CAL_SAMPLES;
    if (fabsf(mean) > CAL_MAX_BIAS_DPS) { setGyroFault(); return; }
    bias = mean; calibrated = true; rate = 0;
    return;
  }
  rate = GYRO_SIGN * (raw - bias) * GYRO_SCALE;
  if (fabsf(rate) > GYRO_MAX_PLAUSIBLE_DPS) {
    if (++gyroImplausible >= GYRO_IMPLAUSIBLE_SAMPLES) { setGyroFault(); return; }
  } else gyroImplausible = 0;
  yaw += rate * dt;
}

void readHall(uint32_t now) {
  noInterrupts(); uint32_t cnt = hallCount; interrupts();
  if (!hallHave || cnt < hallLast) { hallHave = true; hallLast = cnt; return; }
  uint32_t pulses = cnt - hallLast; hallLast = cnt;
  if (pulses) { lastPulseMs = now; odoMm += dirSign * pulses * MM_PER_PULSE; }
  odoT[odoHead] = now; odoV[odoHead] = odoMm; odoHead = (odoHead + 1) & 63; if (odoCount < 64) odoCount++;
  int oldest = (odoHead - odoCount) & 63;
  while (odoCount > 1 && (now - odoT[oldest]) > SPEED_WINDOW_MS) { odoCount--; oldest = (odoHead - odoCount) & 63; }
  uint32_t dtMs = now - odoT[oldest];
  speedMmS = dtMs > 0 ? (int)lroundf((odoMm - odoV[oldest]) / (dtMs / 1000.0f)) : 0;
}

void readUltrasonic(uint32_t now) {
  for (int i = 0; i < 4; i++) if (usNew[i]) { us[i].push(now, usVal[i]); usNew[i] = false; }
  bool moving = (now - lastPulseMs) < STILL_MS;
  bool stuckCheck = moving && buttons.f;
  us[FRONT].evaluate(now, FRONT_STOP_CM, stuckCheck);
  us[LEFT].evaluate(now, SIDE_STOP_CM, false);
  us[RIGHT].evaluate(now, SIDE_STOP_CM, false);
  us[BACK].evaluate(now, BACK_STOP_CM, false);
}

void readRail() {
#if REQUIRE_RAIL_SENSE
  if (digitalRead(PIN_RAIL) == LOW) { if (railLowRun < 100) railLowRun++; } else railLowRun = 0;
  estop = railLowRun >= 5;                            // low for 50 ms
#else
  estop = false;
#endif
  if (estop && armed) doDisarm();
}

void expireCommand(uint32_t now) {
  if (!cmdActive) return;
  if ((int32_t)(now - cmdExpiry) >= 0 || (now - lastCmdMs) >= WATCHDOG_MS) { cmdActive = false; controllerReset(); }
}

Buttons desiredButtons(uint32_t now) {
  Buttons w;
  if (!armed || faultKind || estop || !cmdActive) return w;
  if (cmdKind == 'D') {
    if (!cmdGo || us[FRONT].veto) { controllerReset(); return w; }
    int steer = controllerUpdate(cmdHdg, yaw);
    w.f = true; w.l = steer < 0 && !us[LEFT].veto; w.r = steer > 0 && !us[RIGHT].veto;
    return w;
  }
  switch (cmdDir) {
    case 'F': w.f = !us[FRONT].veto; break;
    case 'B': w.b = !us[BACK].veto; break;
    case 'L': w.l = !us[LEFT].veto; break;
    case 'R': w.r = !us[RIGHT].veto; break;
    default: break;
  }
  return w;
}

Buttons hallCheck(uint32_t now, Buttons w) {
#if HALL_REQUIRED
  if (!(w.f || w.b)) { pressSinceValid = false; return w; }
  if (!pressSinceValid) { pressSince = now; pressSinceValid = true; }
  uint32_t waitingSince = (lastPulseMs > pressSince) ? lastPulseMs : pressSince;
  if ((now - waitingSince) > HALL_TIMEOUT_MS) { enterFault(FAULT_HALL); return Buttons(); }
#else
  (void)now;
#endif
  return w;
}

Buttons interlock(uint32_t now, Buttons w) {
  bool f = w.f, b = w.b, l = w.l, r = w.r;
  Buttons prev = buttons;
  auto markReleases = [&]() {
    if (prev.f && !f) releasedAt[0] = now;
    if (prev.b && !b) releasedAt[1] = now;
    if (prev.l && !l) releasedAt[2] = now;
    if (prev.r && !r) releasedAt[3] = now;
  };
  if (l && r) l = r = false;
  if (f && b) f = b = false;
  markReleases();
  if (f && !prev.f && (int64_t)now - releasedAt[1] < (int64_t)DRIVE_REVERSE_PAUSE_MS) f = false;
  if (b && !prev.b && (int64_t)now - releasedAt[0] < (int64_t)DRIVE_REVERSE_PAUSE_MS) b = false;
  if (!f && (!cmdActive || cmdKind == 'D')) l = r = false;   // a car cannot pivot (bench M excepted)
  markReleases();
  if (l && !prev.l && (int64_t)now - releasedAt[3] < (int64_t)STEER_REVERSE_PAUSE_MS) l = false;
  if (r && !prev.r && (int64_t)now - releasedAt[2] < (int64_t)STEER_REVERSE_PAUSE_MS) r = false;
  markReleases();
  if (b) dirSign = -1; else if (f) dirSign = 1;
  Buttons o; o.f = f; o.b = b; o.l = l; o.r = r;
  return o;
}

void emitTelemetry(uint32_t now) {
  char buf[128];
  if ((int32_t)(now - nextTel) >= 0) {
    nextTel = now + TELEMETRY_MS;
    // aux = hardware self-report for the dashboard (the laptop control code does not use aux):
    //   bit0 PCA9685 answered on I2C, bit1 MPU-6050 answered, bit2 gyro calibrated, bit3 GPS module sending NMEA
    int aux = (pcaOk ? 1 : 0) | (mpuOk ? 2 : 0) | (calibrated ? 4 : 0) |
              ((gpsEver && (now - gpsRxMs) <= GPS_FRESH_MS) ? 8 : 0);
    snprintf(buf, sizeof buf, "T,%lu,%s,%ld,%ld,%ld,%d,%d,%d,%d,%d,%d,%d",
             (unsigned long)now, stateName(), lroundf(yaw * 10), lroundf(rate * 10), lroundf(odoMm), speedMmS,
             us[FRONT].shown(), us[LEFT].shown(), us[RIGHT].shown(), us[BACK].shown(), aux, vetoMask());
    sendFramed(buf);
  }
  if ((int32_t)(now - nextGps) >= 0) {
    nextGps = now + GPS_MS;
    if (gpsEver && (now - gpsRxMs) <= GPS_FRESH_MS)
      snprintf(buf, sizeof buf, "G,%lu,%d,%d,%d,%ld,%ld,%d,%ld", (unsigned long)now, gps.fix, gps.sats, gps.hdop,
               (long)gps.lat, (long)gps.lon, gps.cog, (long)gps.sog);
    else
      snprintf(buf, sizeof buf, "G,%lu,0,0,9999,0,0,-1,0", (unsigned long)now);
    sendFramed(buf);
  }
}

void step(uint32_t now) {
  float dt = 0.01f;
  if (stepStarted) { dt = (now - lastStepMs) / 1000.0f; if (dt < 0) dt = 0; if (dt > 0.1f) dt = 0.1f; }
  lastStepMs = now; stepStarted = true;
  readRail();
  readGyro(dt);
  readHall(now);
  readUltrasonic(now);
  expireCommand(now);
  Buttons want = desiredButtons(now);
  want = hallCheck(now, want);
  want = interlock(now, want);
  buttons = want;
  servosApply(buttons);
  emitTelemetry(now);
}

void ledUpdate(uint32_t now) {
  bool on;
  if (faultKind) on = (now / 120) & 1;                 // fast blink: fault
  else if (armed) on = true;                           // solid: armed
  else if (!calibrated) on = (now / 60) & 1;           // very fast: calibrating (keep the car still)
  else on = (now / 500) & 1;                           // slow blink: disarmed and ready
  digitalWrite(PIN_LED, on ? HIGH : LOW);
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  for (int i = 0; i < 4; i++) { pinMode(TRIG_PIN[i], OUTPUT); digitalWrite(TRIG_PIN[i], LOW); pinMode(ECHO_PIN[i], INPUT); }
  pinMode(PIN_RAIL, INPUT);
  pinMode(PIN_HALL, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_HALL), hallIsr, FALLING);
  Serial2.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);
  Wire.setTimeOut(20);
  pcaInit();                                           // all servo outputs OFF
  mpuInit();
  uint32_t now = millis();
  nextTick = now + 10; nextTel = now; nextGps = now; lastCmdMs = now; lastPulseMs = now - STILL_MS - 1;
}

void loop() {
  uint32_t now = millis();
  serialPoll();
  gpsPoll();
  if ((now - lastUsMs) >= 25) {                        // one sensor every 25 ms => each sensor every 100 ms
    lastUsMs = now;
    usVal[usIndex] = measureCm(usIndex); usNew[usIndex] = true;
    usIndex = (usIndex + 1) & 3;
  }
  now = millis();
  if ((int32_t)(now - nextTick) >= 0) {
    nextTick += 10;
    if ((int32_t)(now - nextTick) > 100) nextTick = now + 10;   // fell far behind: resync
    step(now);
    ledUpdate(now);
  }
}
