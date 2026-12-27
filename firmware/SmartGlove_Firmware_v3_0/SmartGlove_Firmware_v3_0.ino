#include <Wire.h>
#include <math.h>
#include <BLE.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// ============================================================================
// SMART GLOVE FIRMWARE (ESP32) - v3.0  (PCB / perfboard pin map)
//
// Hardware (same as the KiCad PCB "SmartGlove_Hub"):
//   Flex mux  (CD74HC4067): SIG -> GPIO34, 47k SIG->GND, each flex 3.3V -> Cx
//   FSR  mux  (CD74HC4067): SIG -> GPIO35, 10k SIG->GND, each FSR  3.3V -> Cx
//   Mux select (both muxes): S0=18 S1=19 S2=23 S3=5, EN -> GND
//   IMU 1 (hand)    MPU-6050 at 0x68 (AD0 -> GND)  SDA=21 SCL=22
//   IMU 2 (forearm) MPU-6050 at 0x69 (AD0 -> 3.3V) same bus
//   Motors via ULN2803A: 1B=25 2B=26 3B=27 4B=14 5B=13, COM -> 5V
//   Status LED: GPIO2 (ON only while the BLE app is connected)
//   BOOT button (GPIO0): tare / re-zero
//
// What changed vs v2.7.1:
//  1. Flex sensors read through the flex mux (10 channels, C0..C9).
//     Divider is now sensor-to-3.3V + 47k-to-GND, so bending LOWERS the ADC
//     count (BEND_DIRECTION = -1). An unplugged channel reads ~0 and is
//     forced to 0 % by the health check, so you can plug in sensors one by one.
//  2. FSRs read through the FSR mux (16 channels, C0..C15) -> "fsr" array, 0..100 %.
//  3. Two IMUs: "rot" = hand, "rot2" = forearm, "wrist" = hand minus forearm.
//  4. Status LED on GPIO2: ON when the app is connected over BLE, OFF otherwise.
//  5. Kept from v2.7.1: glitch fixes (health check, median, hysteresis,
//     3-frame bend confirm, averaged auto-zero), IMU auto-reconnect, haptics.
// ============================================================================

// ----------------------------------------------------------------------------
// 1. PINS
// ----------------------------------------------------------------------------
#define FLEX_SIG_PIN   34
#define FSR_SIG_PIN    35
const int MUX_S[4] = {18, 19, 23, 5};   // S0, S1, S2, S3

#define LED_STATUS_PIN 2
#define TARE_PIN       0                // BOOT button

#define SDA_PIN        21
#define SCL_PIN        22
#define I2C_SPEED      100000

#define MOTOR_PIN_THUMB   25   // ULN 1B
#define MOTOR_PIN_INDEX   26   // ULN 2B
#define MOTOR_PIN_MIDDLE  27   // ULN 3B
#define MOTOR_PIN_RING    14   // ULN 4B (may twitch briefly at boot)
#define MOTOR_PIN_PINKY   13   // ULN 5B

#define NUM_FLEX   10          // flex mux C0..C9
#define NUM_FSR    16          // FSR mux  C0..C15

#define STREAM_INTERVAL_MS 25  // 40 Hz

// ----------------------------------------------------------------------------
// 2. TUNABLES
// ----------------------------------------------------------------------------
// Flex: 3.3V -> flex -> SIG -> 47k -> GND. Bending raises flex resistance,
// so the SIG voltage DROPS. If your bend reads backwards, change to (+1).
#define BEND_DIRECTION        (-1)

#define MUX_SETTLE_US         60     // wait after switching channel
#define FLEX_SAMPLES          5      // median-of-N per channel per frame
#define FSR_SAMPLES           3      // average-of-N per channel per frame

#define HYST_ENTER_COUNTS     60
#define HYST_EXIT_COUNTS      35
#define DEFAULT_SPAN_COUNTS   750
#define MAX_SPAN_COUNTS       2500
#define SPAN_GROW_FRAMES      6
#define OUT_MIN_PCT           3

#define ADC_OPEN_THRESHOLD    3950   // stuck at rail: shorted sensor / wiring fault
#define ADC_SHORT_THRESHOLD   60     // ~0: no sensor plugged in on this channel
#define NOISE_FLOAT_COUNTS    90
#define HEALTH_BAD_FRAMES     4
#define HEALTH_GOOD_FRAMES    20
#define BASELINE_TRACK_ALPHA  0.002f
#define BEND_CONFIRM_FRAMES   3

// FSR: 3.3V -> FSR -> SIG -> 10k -> GND. Pressing raises the count.
#define FSR_DEADBAND          80     // counts treated as "not pressed"
#define FSR_FULL_SCALE        3500   // counts treated as 100 %

// Haptics
#define MOTOR_PWM_FREQ    20000
#define MOTOR_PWM_BITS    8
#define MOTOR_MAX_DUTY    190
#define MOTOR_KICK_MS     20
#define HAPTIC_MIN_MS     10
#define HAPTIC_MAX_MS     3000

// ----------------------------------------------------------------------------
// 3. BLE
// ----------------------------------------------------------------------------
#define DEVICE_NAME "SmartGlove-BLE"
BLEStream bleSerial;

// ----------------------------------------------------------------------------
// 4. STATE
// ----------------------------------------------------------------------------
uint32_t lastStreamTime = 0, lastDiagnosticTime = 0, lastImuTime = 0, seq = 0;

struct FlexChannel {
  float baseline    = 2000;
  int   span        = DEFAULT_SPAN_COUNTS;
  float filtered    = 0;
  bool  bending     = false;
  bool  healthy     = false;
  int   badFrames   = 0;
  int   goodFrames  = 0;
  int   growFrames  = 0;
  int   lastRaw     = 0;
  int   lastSpread  = 0;
  int   outPct      = 0;
  int   enterFrames = 0;
  long  rezeroSum   = 0;
};
FlexChannel flex[NUM_FLEX];

int fsrRaw[NUM_FSR];
int fsrPct[NUM_FSR];

struct Imu {
  uint8_t  addr;
  bool     active = false;
  int      failCount = 0;
  uint32_t lastRetry = 0;
  float roll = 0, pitch = 0, yaw = 0;
  float rollOff = 0, pitchOff = 0, yawOff = 0;
};
Imu imu[2];   // [0] = hand (0x68), [1] = forearm (0x69)

char jsonBuffer[640];

// ----------------------------------------------------------------------------
// 5. MUX
// ----------------------------------------------------------------------------
void setupMux() {
  for (int b = 0; b < 4; b++) { pinMode(MUX_S[b], OUTPUT); digitalWrite(MUX_S[b], LOW); }
}

void muxSelect(int ch) {
  for (int b = 0; b < 4; b++) digitalWrite(MUX_S[b], (ch >> b) & 1);
  delayMicroseconds(MUX_SETTLE_US);
}

void sortSmall(int *a, int n) {
  for (int i = 1; i < n; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
}

// Median of FLEX_SAMPLES on the flex SIG pin (channel already selected).
int readFlexMedian(int &spread) {
  (void)analogRead(FLEX_SIG_PIN);          // discard: sample cap still holds old channel
  int s[FLEX_SAMPLES];
  for (int i = 0; i < FLEX_SAMPLES; i++) s[i] = analogRead(FLEX_SIG_PIN);
  sortSmall(s, FLEX_SAMPLES);
  spread = s[FLEX_SAMPLES - 1] - s[0];
  return s[FLEX_SAMPLES / 2];
}

int readFsrAvg() {
  (void)analogRead(FSR_SIG_PIN);
  long sum = 0;
  for (int i = 0; i < FSR_SAMPLES; i++) sum += analogRead(FSR_SIG_PIN);
  return (int)(sum / FSR_SAMPLES);
}

// ----------------------------------------------------------------------------
// 6. FLEX PROCESSING
// ----------------------------------------------------------------------------
bool rawLooksHealthy(int raw, int spread) {
  if (raw >= ADC_OPEN_THRESHOLD)   return false;
  if (raw <= ADC_SHORT_THRESHOLD)  return false;
  if (spread > NOISE_FLOAT_COUNTS) return false;
  return true;
}

void calibrateFlex() {
  Serial.println("[CALIB] Hold hand flat...");
  long sum[NUM_FLEX] = {0};
  int good[NUM_FLEX] = {0};
  const int ROUNDS = 30;
  for (int r = 0; r < ROUNDS; r++) {
    for (int ch = 0; ch < NUM_FLEX; ch++) {
      muxSelect(ch);
      int spread;
      int raw = readFlexMedian(spread);
      if (rawLooksHealthy(raw, spread)) { sum[ch] += raw; good[ch]++; }
    }
    delay(4);
  }
  for (int ch = 0; ch < NUM_FLEX; ch++) {
    FlexChannel &c = flex[ch];
    if (good[ch] >= ROUNDS / 2) {
      c.baseline = (float)sum[ch] / good[ch];
      c.healthy = true;
      c.goodFrames = HEALTH_GOOD_FRAMES;
    } else {
      c.healthy = false;
      c.goodFrames = 0;
    }
    c.badFrames = 0; c.filtered = 0; c.bending = false; c.enterFrames = 0;
    c.span = DEFAULT_SPAN_COUNTS; c.growFrames = 0; c.rezeroSum = 0; c.outPct = 0;
    Serial.printf("[CALIB] Flex C%d: %s base=%d\n", ch,
                  c.healthy ? "OK      " : "no sensor", (int)c.baseline);
  }
}

// One frame for one flex channel (channel must be selected). Returns 0..100.
int processFlex(int ch) {
  FlexChannel &c = flex[ch];
  int spread;
  int raw = readFlexMedian(spread);
  c.lastRaw = raw;
  c.lastSpread = spread;

  if (rawLooksHealthy(raw, spread)) {
    c.badFrames = 0;
    if (!c.healthy) {
      if (c.goodFrames == 0) c.rezeroSum = 0;
      c.rezeroSum += raw;
      if (++c.goodFrames >= HEALTH_GOOD_FRAMES) {
        c.healthy = true;
        c.baseline = (float)c.rezeroSum / c.goodFrames;
        c.filtered = 0; c.bending = false; c.enterFrames = 0;
        Serial.printf("[FLEX] C%d sensor detected, auto-zeroed at %d\n", ch, (int)c.baseline);
      }
    }
  } else {
    c.goodFrames = 0;
    c.rezeroSum = 0;
    if (c.healthy && ++c.badFrames >= HEALTH_BAD_FRAMES) {
      c.healthy = false;
      Serial.printf("[FLEX] C%d sensor lost (raw=%d spread=%d) -> 0%%\n", ch, raw, spread);
    }
  }
  if (!c.healthy) {
    c.filtered = 0; c.bending = false; c.enterFrames = 0; c.outPct = 0;
    return 0;
  }

  int delta = BEND_DIRECTION * (raw - (int)c.baseline);

  if (!c.bending) {
    if (delta > HYST_ENTER_COUNTS) {
      if (++c.enterFrames >= BEND_CONFIRM_FRAMES) c.bending = true;
    } else {
      c.enterFrames = 0;
    }
  } else if (delta < HYST_EXIT_COUNTS) {
    c.bending = false;
    c.enterFrames = 0;
  }

  if (!c.bending && delta < HYST_EXIT_COUNTS) {
    c.baseline += (raw - c.baseline) * BASELINE_TRACK_ALPHA;
  }

  if (delta > c.span && delta < MAX_SPAN_COUNTS) {
    if (++c.growFrames >= SPAN_GROW_FRAMES) c.span = delta;
  } else {
    c.growFrames = 0;
  }

  float pct = 0;
  if (c.bending) {
    int eff = c.span - HYST_EXIT_COUNTS;
    if (eff < 100) eff = 100;
    pct = ((float)(delta - HYST_EXIT_COUNTS) / (float)eff) * 100.0f;
    pct = constrain(pct, 0.0f, 100.0f);
  }

  c.filtered = 0.70f * c.filtered + 0.30f * pct;
  int out = (int)round(c.filtered);
  if (out < OUT_MIN_PCT) out = 0;
  c.outPct = out;
  return out;
}

// ----------------------------------------------------------------------------
// 7. FSR PROCESSING
// ----------------------------------------------------------------------------
int fsrToPct(int raw) {
  if (raw <= FSR_DEADBAND) return 0;
  long p = (long)(raw - FSR_DEADBAND) * 100 / (FSR_FULL_SCALE - FSR_DEADBAND);
  return (int)constrain(p, 0L, 100L);
}

// Scan all 16 channels: flex on C0..C9, FSR on C0..C15 (same select lines).
void scanSensors(int *flexOut) {
  for (int ch = 0; ch < NUM_FSR; ch++) {
    muxSelect(ch);
    if (ch < NUM_FLEX) flexOut[ch] = processFlex(ch);
    fsrRaw[ch] = readFsrAvg();
    fsrPct[ch] = fsrToPct(fsrRaw[ch]);
  }
}

// ----------------------------------------------------------------------------
// 8. IMUs (MPU-6050 x2)
// ----------------------------------------------------------------------------
bool testI2C(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

bool initMPU(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B); Wire.write(0x00);
  if (Wire.endTransmission(true) != 0) return false;
  delay(10);
  Wire.beginTransmission(addr); Wire.write(0x19); Wire.write(0x04); Wire.endTransmission(true); // 200 Hz
  Wire.beginTransmission(addr); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(true); // DLPF 42 Hz
  Wire.beginTransmission(addr); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(true); // +-500 dps
  Wire.beginTransmission(addr); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(true); // +-4 g
  delay(20);
  return true;
}

void detectImu(int i) {
  Imu &u = imu[i];
  u.active = testI2C(u.addr) && initMPU(u.addr);
  u.failCount = 0;
  Serial.printf("[IMU] IMU %d (%s) at 0x%02X: %s\n", i + 1, i == 0 ? "hand" : "forearm",
                u.addr, u.active ? "found" : "not found");
}

bool readMPU(uint8_t addr, float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)addr, (size_t)14, (bool)true) != 14) return false;
  int16_t rAx = (Wire.read() << 8) | Wire.read();
  int16_t rAy = (Wire.read() << 8) | Wire.read();
  int16_t rAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();
  int16_t rGx = (Wire.read() << 8) | Wire.read();
  int16_t rGy = (Wire.read() << 8) | Wire.read();
  int16_t rGz = (Wire.read() << 8) | Wire.read();
  ax = rAx / 8192.0f; ay = rAy / 8192.0f; az = rAz / 8192.0f;
  gx = rGx / 65.5f;   gy = rGy / 65.5f;   gz = rGz / 65.5f;
  return true;
}

void updateImu(int i, uint32_t now, float dt) {
  Imu &u = imu[i];
  if (!u.active) {
    if (now - u.lastRetry > 2000) { u.lastRetry = now; detectImu(i); }
    return;
  }
  float ax, ay, az, gx, gy, gz;
  if (!readMPU(u.addr, ax, ay, az, gx, gy, gz)) {
    if (++u.failCount >= 10) {
      Serial.printf("[IMU] Lost IMU %d, re-detecting...\n", i + 1);
      u.active = false; u.failCount = 0; u.lastRetry = 0;
    }
    return;
  }
  u.failCount = 0;
  if (fabsf(gx) < 0.4f) gx = 0;
  if (fabsf(gy) < 0.4f) gy = 0;
  if (fabsf(gz) < 0.4f) gz = 0;
  float accPitch = atan2f(ay, sqrtf(ax * ax + az * az)) * (180.0f / M_PI);
  float accRoll  = atan2f(-ax, az) * (180.0f / M_PI);
  u.pitch = 0.95f * (u.pitch + gy * dt) + 0.05f * accPitch;
  u.roll  = 0.95f * (u.roll  + gx * dt) + 0.05f * accRoll;
  u.yaw   = u.yaw + gz * dt;
}

int wrapDeg(int a) {
  while (a > 180) a -= 360;
  while (a < -180) a += 360;
  return a;
}

// ----------------------------------------------------------------------------
// 9. HAPTICS (unchanged from v2.7.1)
// ----------------------------------------------------------------------------
const int motorPins[5] = {
  MOTOR_PIN_THUMB, MOTOR_PIN_INDEX, MOTOR_PIN_MIDDLE, MOTOR_PIN_RING, MOTOR_PIN_PINKY
};

struct Motor {
  bool     active    = false;
  uint8_t  intensity = 0;
  uint8_t  pattern   = 0;
  uint32_t start     = 0;
  uint32_t dur       = 0;
  int      duty      = 0;
};
Motor motors[5];

void setMotorDuty(int m, int duty) {
  if (duty == motors[m].duty) return;
  motors[m].duty = duty;
  ledcWrite(motorPins[m], duty);
}

void setupHaptics() {
  for (int m = 0; m < 5; m++) {
    ledcAttach(motorPins[m], MOTOR_PWM_FREQ, MOTOR_PWM_BITS);
    ledcWrite(motorPins[m], 0);
    motors[m].duty = 0;
  }
  Serial.println("[HAPTIC] 5 motors ready (GPIO 25,26,27,14,13)");
}

void stopAllMotors() {
  for (int m = 0; m < 5; m++) { motors[m].active = false; setMotorDuty(m, 0); }
}

void startHaptic(int motor, int intensity, int durMs, int pattern) {
  intensity = constrain(intensity, 0, 255);
  durMs     = constrain(durMs, HAPTIC_MIN_MS, HAPTIC_MAX_MS);
  pattern   = constrain(pattern, 0, 4);
  int first = (motor < 0) ? 0 : motor;
  int last  = (motor < 0) ? 4 : motor;
  if (first > 4) return;
  last = min(last, 4);
  for (int m = first; m <= last; m++) {
    motors[m].active    = intensity > 0;
    motors[m].intensity = intensity;
    motors[m].pattern   = pattern;
    motors[m].start     = millis();
    motors[m].dur       = durMs;
    if (!motors[m].active) setMotorDuty(m, 0);
  }
}

float patternLevel(uint8_t pattern, float f) {
  switch (pattern) {
    case 1:  return (f < 0.33f || f >= 0.67f) ? 1.0f : 0.0f;
    case 2:  return ((int)(f * 5.0f) % 2 == 0) ? 1.0f : 0.0f;
    case 3:  return f;
    case 4:  return (f < 0.25f) ? 0.6f : (f < 0.45f ? 0.0f : 1.0f);
    default: return 1.0f;
  }
}

void updateHaptics(uint32_t now) {
  for (int m = 0; m < 5; m++) {
    Motor &mo = motors[m];
    if (!mo.active) continue;
    uint32_t t = now - mo.start;
    if (t >= mo.dur) { mo.active = false; setMotorDuty(m, 0); continue; }
    float level = patternLevel(mo.pattern, (float)t / (float)mo.dur);
    int duty = (int)(mo.intensity * level * MOTOR_MAX_DUTY / 255.0f);
    if (duty > 0 && mo.pattern != 3 && t < MOTOR_KICK_MS) duty = MOTOR_MAX_DUTY;
    setMotorDuty(m, duty);
  }
}

// ----------------------------------------------------------------------------
// 10. COMMANDS (same format as v2.7.1)
//   {"cmd":"haptic","motor":0..4 or -1,"intensity":0..255,"duration":ms,"pattern":0..4}
//   {"cmd":"stop"}     "tare" / "zero"
// ----------------------------------------------------------------------------
void tareAll() {
  calibrateFlex();
  for (int i = 0; i < 2; i++) {
    imu[i].rollOff = imu[i].roll; imu[i].pitchOff = imu[i].pitch; imu[i].yawOff = imu[i].yaw;
  }
  Serial.println("[TARE] Orientation & flex sensors re-zeroed");
}

int jsonInt(const String &s, const char *key, int def) {
  String k = String("\"") + key + "\"";
  int i = s.indexOf(k);
  if (i < 0) return def;
  i = s.indexOf(':', i + k.length());
  if (i < 0) return def;
  i++;
  while (i < (int)s.length() && s[i] == ' ') i++;
  return s.substring(i).toInt();
}

void handleCommand(String line) {
  line.trim();
  if (line.length() == 0) return;
  if (line.indexOf("tare") >= 0 || line.indexOf("zero") >= 0) { tareAll(); return; }
  if (line.indexOf("\"stop\"") >= 0) { stopAllMotors(); Serial.println("[HAPTIC] Stop all"); return; }
  if (line.indexOf("\"haptic\"") >= 0) {
    int motor     = jsonInt(line, "motor", -1);
    int intensity = jsonInt(line, "intensity", 200);
    int duration  = jsonInt(line, "duration", 120);
    int pattern   = jsonInt(line, "pattern", 0);
    startHaptic(motor, intensity, duration, pattern);
    Serial.printf("[HAPTIC] motor=%d intensity=%d duration=%d pattern=%d\n",
                  motor, intensity, duration, pattern);
  }
}

// ----------------------------------------------------------------------------
// 11. SETUP
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== SMART GLOVE v3.0 (mux + 2 IMUs + haptics + status LED) ===");

  pinMode(LED_STATUS_PIN, OUTPUT);
  digitalWrite(LED_STATUS_PIN, LOW);
  pinMode(TARE_PIN, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  (void)analogRead(FLEX_SIG_PIN);
  (void)analogRead(FSR_SIG_PIN);

  setupMux();
  calibrateFlex();

  imu[0].addr = 0x68;
  imu[1].addr = 0x69;
  Wire.begin(SDA_PIN, SCL_PIN, (uint32_t)I2C_SPEED);
  delay(15);
  detectImu(0);
  detectImu(1);

  setupHaptics();

  bleSerial.begin(DEVICE_NAME);
  Serial.println("[BLE] Advertising as 'SmartGlove-BLE' (LED turns ON when connected)");
  Serial.println("[READY] Streaming live!\n");

  lastStreamTime = lastImuTime = lastDiagnosticTime = millis();
}

// ----------------------------------------------------------------------------
// 12. LOOP
// ----------------------------------------------------------------------------
void loop() {
  static uint32_t lastTareBtn = 0;
  if (digitalRead(TARE_PIN) == LOW && (millis() - lastTareBtn > 600)) {
    lastTareBtn = millis();
    tareAll();
  }

  static String serBuf, bleBuf;
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch != '\n' && ch != '\r') serBuf += ch;
    if (ch == '\n' || ch == '}' || serBuf.length() > 200) { handleCommand(serBuf); serBuf = ""; }
  }
  while (bleSerial.available()) {
    char ch = (char)bleSerial.read();
    if (ch != '\n' && ch != '\r') bleBuf += ch;
    if (ch == '\n' || ch == '}' || bleBuf.length() > 200) { handleCommand(bleBuf); bleBuf = ""; }
  }

  uint32_t now = millis();
  updateHaptics(now);

  // Status LED: ON only while the app is connected
  bool connected = bleSerial.isConnected();
  digitalWrite(LED_STATUS_PIN, connected ? HIGH : LOW);

  // IMUs (both, every loop)
  float dt = (now - lastImuTime) / 1000.0f;
  if (dt <= 0 || dt > 0.2f) dt = 0.025f;
  lastImuTime = now;
  updateImu(0, now, dt);
  updateImu(1, now, dt);

  // 40 Hz stream
  if (now - lastStreamTime < STREAM_INTERVAL_MS) return;
  lastStreamTime = now;
  seq++;

  int fx[NUM_FLEX] = {0};
  scanSensors(fx);

  // fok: bit f set if finger f (channels 2f, 2f+1) has at least one healthy sensor
  int okMask = 0;
  for (int f = 0; f < 5; f++)
    if (flex[2 * f].healthy || flex[2 * f + 1].healthy) okMask |= (1 << f);

  int r1 = wrapDeg((int)round(imu[0].roll  - imu[0].rollOff));
  int p1 = wrapDeg((int)round(imu[0].pitch - imu[0].pitchOff));
  int y1 = wrapDeg((int)round(imu[0].yaw   - imu[0].yawOff));
  int r2 = wrapDeg((int)round(imu[1].roll  - imu[1].rollOff));
  int p2 = wrapDeg((int)round(imu[1].pitch - imu[1].pitchOff));
  int y2 = wrapDeg((int)round(imu[1].yaw   - imu[1].yawOff));
  int wR = imu[1].active ? wrapDeg(r1 - r2) : 0;
  int wP = imu[1].active ? wrapDeg(p1 - p2) : 0;
  int wY = imu[1].active ? wrapDeg(y1 - y2) : 0;

  int len = snprintf(jsonBuffer, sizeof(jsonBuffer),
    "{\"seq\":%lu,"
    "\"rot\":[%d,%d,%d],"
    "\"imu\":[%d,%d,%d,0.00],"
    "\"rot2\":[%d,%d,%d],"
    "\"wrist\":[%d,%d,%d],"
    "\"fx\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d],"
    "\"fok\":%d,"
    "\"fsr\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d],"
    "\"mot\":[%d,%d,%d,%d,%d]}\n",
    (unsigned long)seq, r1, p1, y1, r1, p1, y1, r2, p2, y2, wR, wP, wY,
    fx[0], fx[1], fx[2], fx[3], fx[4], fx[5], fx[6], fx[7], fx[8], fx[9],
    okMask,
    fsrPct[0], fsrPct[1], fsrPct[2], fsrPct[3], fsrPct[4], fsrPct[5], fsrPct[6], fsrPct[7],
    fsrPct[8], fsrPct[9], fsrPct[10], fsrPct[11], fsrPct[12], fsrPct[13], fsrPct[14], fsrPct[15],
    motors[0].duty, motors[1].duty, motors[2].duty, motors[3].duty, motors[4].duty);

  if (len > 0 && len < (int)sizeof(jsonBuffer)) {
    Serial.print(jsonBuffer);
    bleSerial.print(jsonBuffer);
  }

  // Diagnostic line every second (channel C0 of both muxes + status)
  if (now - lastDiagnosticTime > 1000) {
    lastDiagnosticTime = now;
    FlexChannel &c = flex[0];
    Serial.printf("[DIAG] FLEX C0 %s bend=%3d%% adc=%4d base=%4d | FSR C0 adc=%4d press=%3d%% | "
                  "IMU1 %s R=%4d P=%4d | IMU2 %s | BLE %s\n",
      c.healthy ? "OK  " : "NONE", c.outPct, c.lastRaw, (int)c.baseline,
      fsrRaw[0], fsrPct[0],
      imu[0].active ? "OK  " : "NONE", r1, p1,
      imu[1].active ? "OK  " : "NONE",
      connected ? "CONNECTED (LED on)" : "ADVERTISING (LED off)");
  }
}
