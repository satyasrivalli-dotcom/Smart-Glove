#include <Wire.h>
#include <math.h>
#include <BLE.h>
#include "driver/rtc_io.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// ============================================================================
// SMART GLOVE FIRMWARE (ESP32) - 5-FINGER FLEX + MPU-6050 IMU
// v2.7 - Phantom-bend fix + IMU auto-reconnect + HAPTICS (5 motors, ULN2803A)
//
// What changed vs v2.5:
//  1. Middle-finger pin back on GPIO 32 WITH the internal pull-up actually
//     enabled (v2.5 read GPIO 34, which has no pull-up -> pin floated).
//  2. Sensor health check: open / shorted / floating sensor => 0 %, never bends.
//  3. Signed delta: only an ADC RISE counts as bending (v2.5 used abs(), so
//     any noise or drift in either direction curled the finger).
//  4. Median-of-9 oversampling per frame instead of one raw sample.
//  5. Hysteresis (enter 60 / exit 35 counts) instead of a 25-count deadband.
//  6. Span only grows on a sustained reading, not a single noise spike.
//  7. Slow baseline re-tracking while the finger is straight (thermal drift).
// ============================================================================

// ----------------------------------------------------------------------------
// 1. PIN CONFIGURATION & TEST MODES
// ----------------------------------------------------------------------------
#define SINGLE_FINGER_MODE     true
#define MIRROR_TO_ALL_FINGERS  false

// 2-wire wiring (flex pin1 -> GND, flex pin2 -> GPIO 32) needs the internal
// pull-up. Only GPIO 32/33 (and other non-input-only RTC pins) have one.
// GPIO 34/35/36/39 have NO pull-up: on those pins you MUST add an external
// resistor (3.3V -> 47k -> pin -> flex -> GND), otherwise the pin floats.
#define FLEX_PIN_THUMB   36   // needs external divider
#define FLEX_PIN_INDEX   39   // needs external divider
#define FLEX_PIN_MIDDLE  32   // internal pull-up OK (2-wire test sensor)
#define FLEX_PIN_RING    35   // needs external divider
#define FLEX_PIN_PINKY   33   // internal pull-up OK (moved off 32)

#define TARE_PIN         0    // Built-in 'BOOT' button on ESP32

#define DEFAULT_SDA_PIN  21
#define DEFAULT_SCL_PIN  22
#define ALT_SDA_PIN      22
#define ALT_SCL_PIN      21
#define I2C_SPEED        100000

#define STREAM_INTERVAL_MS 25  // 40 Hz

// ----------------------------------------------------------------------------
// 1c. HAPTICS (5 coin motors via ULN2803A) - pins from the PCB pin map
// ----------------------------------------------------------------------------
// ESP32 pin -> ULN2803A IN1..IN5. Motor (+) -> 5V, motor (-) -> ULN OUT1..OUT5.
// ULN pin 9 -> GND, ULN pin 10 (COM) -> 5V (turns on its flyback diodes).
#define MOTOR_PIN_THUMB   13
#define MOTOR_PIN_INDEX   16
#define MOTOR_PIN_MIDDLE  17
#define MOTOR_PIN_RING    27
#define MOTOR_PIN_PINKY   26

#define MOTOR_PWM_FREQ    20000   // 20 kHz: above hearing, no whine
#define MOTOR_PWM_BITS    8       // duty 0..255
// Motors run from 5V, the ULN2803A drops ~1V, so the motor sees ~4V at full on.
// 3V coin motors: cap duty at ~75% so the average stays near 3V.
#define MOTOR_MAX_DUTY    190
#define MOTOR_KICK_MS     20      // brief full-power kick so weak buzzes still start
#define HAPTIC_MIN_MS     10
#define HAPTIC_MAX_MS     3000    // safety: no command can run a motor longer

// ----------------------------------------------------------------------------
// 1b. FLEX SIGNAL-CONDITIONING TUNABLES
// ----------------------------------------------------------------------------
// With a pull-up to 3.3V and the sensor to GND, bending raises resistance,
// so the ADC count goes UP (report: ~1630 flat -> 2400+ bent).
// If your divider is wired the other way round, set this to -1.
#define BEND_DIRECTION        (+1)

#define FLEX_SAMPLES          9      // median-of-N per frame
#define HYST_ENTER_COUNTS     60     // delta needed to start registering a bend
#define HYST_EXIT_COUNTS      35     // delta below which finger snaps back to 0
#define DEFAULT_SPAN_COUNTS   750    // flat -> fully bent (from Milestone 2 data)
#define MAX_SPAN_COUNTS       2000
#define SPAN_GROW_FRAMES      6      // frames a bigger reading must persist
#define OUT_MIN_PCT           3      // anything below this is reported as 0 %

// Sensor health limits (12-bit ADC)
#define ADC_OPEN_THRESHOLD    3950   // ~rail: sensor unplugged / open wire
#define ADC_SHORT_THRESHOLD   60     // ~GND: sensor shorted / pin floating low
#define NOISE_FLOAT_COUNTS    90     // spread inside one median burst => floating
#define HEALTH_BAD_FRAMES     4      // consecutive bad frames before declaring fault
#define HEALTH_GOOD_FRAMES    20     // consecutive good frames before trusting again

#define BASELINE_TRACK_ALPHA  0.002f // slow re-zero while straight (~12 s @ 40 Hz)
#define BEND_CONFIRM_FRAMES   3      // GLITCH FIX: bend must persist 3 frames (75 ms)

// ----------------------------------------------------------------------------
// 2. BLE (Nordic UART via BLEStream - ESP32 Core 4.0.0)
// ----------------------------------------------------------------------------
#define DEVICE_NAME "SmartGlove-BLE"
BLEStream bleSerial;

// ----------------------------------------------------------------------------
// 3. STATE VARIABLES
// ----------------------------------------------------------------------------
uint32_t lastStreamTime = 0;
uint32_t lastDiagnosticTime = 0;
uint32_t lastImuTime = 0;
uint32_t seq = 0;

const int flexPins[5] = {
  FLEX_PIN_THUMB, FLEX_PIN_INDEX, FLEX_PIN_MIDDLE, FLEX_PIN_RING, FLEX_PIN_PINKY
};

struct FlexChannel {
  float baseline   = 2000;
  int   span       = DEFAULT_SPAN_COUNTS;
  float filtered   = 0;
  bool  bending    = false;   // hysteresis state
  bool  healthy    = false;
  int   badFrames  = 0;
  int   goodFrames = 0;
  int   growFrames = 0;
  int   lastRaw    = 0;
  int   lastSpread = 0;
  int   outPct     = 0;
  int   enterFrames = 0;      // GLITCH FIX: consecutive frames above enter threshold
  long  rezeroSum   = 0;      // GLITCH FIX: sum of good frames used for auto-zero
};
FlexChannel flex[5];

uint8_t mpuAddr = 0x68;
bool mpuActive = false;
int actualSda = DEFAULT_SDA_PIN;
int actualScl = DEFAULT_SCL_PIN;

float roll = 0, pitch = 0, yaw = 0;
float rollOffset = 0, pitchOffset = 0, yawOffset = 0;

char jsonBuffer[400];

// ----------------------------------------------------------------------------
// 4. MPU-6050 DRIVER (unchanged)
// ----------------------------------------------------------------------------
bool testI2C(uint8_t addr) {
  Wire.beginTransmission(addr);
  return (Wire.endTransmission() == 0);
}

bool initMPU(uint8_t addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B); Wire.write(0x00);  // Wake up
  if (Wire.endTransmission(true) != 0) return false;
  delay(10);

  Wire.beginTransmission(addr); Wire.write(0x19); Wire.write(0x04); Wire.endTransmission(true); // 200Hz
  Wire.beginTransmission(addr); Wire.write(0x1A); Wire.write(0x03); Wire.endTransmission(true); // DLPF 42Hz
  Wire.beginTransmission(addr); Wire.write(0x1B); Wire.write(0x08); Wire.endTransmission(true); // Gyro ±500°/s
  Wire.beginTransmission(addr); Wire.write(0x1C); Wire.write(0x08); Wire.endTransmission(true); // Accel ±4g
  delay(20);
  return true;
}

bool detectAndSetupIMU() {
  const int pairs[2][2] = { {DEFAULT_SDA_PIN, DEFAULT_SCL_PIN}, {ALT_SDA_PIN, ALT_SCL_PIN} };
  const uint8_t addrs[2] = { 0x68, 0x69 };

  for (int p = 0; p < 2; p++) {
    int sda = pairs[p][0], scl = pairs[p][1];
    Wire.end(); delay(5);
    Wire.begin(sda, scl, (uint32_t)I2C_SPEED);
    delay(15);
    for (int a = 0; a < 2; a++) {
      if (testI2C(addrs[a]) && initMPU(addrs[a])) {
        actualSda = sda; actualScl = scl; mpuAddr = addrs[a]; mpuActive = true;
        Serial.printf("[IMU] MPU-6050 at 0x%02X on SDA=D%d, SCL=D%d\n", mpuAddr, actualSda, actualScl);
        return true;
      }
    }
  }
  Serial.println("[IMU] MPU-6050 not detected. Flex sensors will stream normally.");
  mpuActive = false;
  return false;
}

bool readMPU(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  if (!mpuActive) return false;

  Wire.beginTransmission(mpuAddr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;

  if (Wire.requestFrom((uint8_t)mpuAddr, (size_t)14, (bool)true) != 14) return false;

  int16_t rawAx = (Wire.read() << 8) | Wire.read();
  int16_t rawAy = (Wire.read() << 8) | Wire.read();
  int16_t rawAz = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read(); // skip temp
  int16_t rawGx = (Wire.read() << 8) | Wire.read();
  int16_t rawGy = (Wire.read() << 8) | Wire.read();
  int16_t rawGz = (Wire.read() << 8) | Wire.read();

  ax = rawAx / 8192.0f; ay = rawAy / 8192.0f; az = rawAz / 8192.0f;
  gx = rawGx / 65.5f;   gy = rawGy / 65.5f;   gz = rawGz / 65.5f;
  return true;
}

// ----------------------------------------------------------------------------
// 5. FLEX ACQUISITION
// ----------------------------------------------------------------------------
bool pinHasInternalPullup(int pin) {
  // Input-only pads 34-39 have no pull resistors at all.
  return !(pin >= 34 && pin <= 39);
}

// analogRead() (IDF 5 oneshot driver) reconfigures the pad and clears pulls,
// so the pull-up must be (re)applied AFTER the channel has been attached.
void applyFlexPullups() {
  for (int f = 0; f < 5; f++) {
#if SINGLE_FINGER_MODE
    if (f != 2) continue;
#endif
    int pin = flexPins[f];
    if (!pinHasInternalPullup(pin)) continue;
    gpio_num_t g = (gpio_num_t)pin;
    if (rtc_gpio_is_valid_gpio(g)) {
      rtc_gpio_pulldown_dis(g);
      rtc_gpio_pullup_en(g);
    }
  }
}

void sortSmall(int *a, int n) {
  for (int i = 1; i < n; i++) {
    int v = a[i], j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
}

// Median of FLEX_SAMPLES reads; also reports the burst spread (max-min of
// the middle 5 samples) which is large when the pin is floating.
int readFlexMedian(int pin, int &spread) {
  // GLITCH FIX: re-assert the pull-up before every burst. If it ever gets
  // cleared, an unplugged pin floats, can pass the health check, auto-zero
  // and then drift into a phantom bend. With the pull-up held, an unplugged
  // pin always sits at the rail and is forced to 0 %.
  if (pinHasInternalPullup(pin) && rtc_gpio_is_valid_gpio((gpio_num_t)pin)) {
    rtc_gpio_pulldown_dis((gpio_num_t)pin);
    rtc_gpio_pullup_en((gpio_num_t)pin);
  }
  int s[FLEX_SAMPLES];
  for (int i = 0; i < FLEX_SAMPLES; i++) {
    s[i] = analogRead(pin);
    delayMicroseconds(40);
  }
  sortSmall(s, FLEX_SAMPLES);
  int m = FLEX_SAMPLES / 2;
  spread = s[m + 2] - s[m - 2];
  return s[m];
}

bool rawLooksHealthy(int raw, int spread) {
  if (raw >= ADC_OPEN_THRESHOLD)  return false; // open circuit (pulled to rail)
  if (raw <= ADC_SHORT_THRESHOLD) return false; // shorted / floating at GND
  if (spread > NOISE_FLOAT_COUNTS) return false; // floating pin picks up noise
  return true;
}

void calibrateChannel(int f, int samples) {
  long sum = 0;
  int good = 0;
  for (int s = 0; s < samples; s++) {
    int spread;
    int raw = readFlexMedian(flexPins[f], spread);
    if (rawLooksHealthy(raw, spread)) { sum += raw; good++; }
    delay(4);
  }
  FlexChannel &c = flex[f];
  if (good >= samples / 2) {
    c.baseline = (float)sum / good;
    c.healthy = true;
    c.goodFrames = HEALTH_GOOD_FRAMES;
  } else {
    c.healthy = false;   // stays at 0 % until a real sensor shows up
    c.goodFrames = 0;
  }
  c.badFrames = 0;
  c.filtered = 0;
  c.bending = false;
  c.enterFrames = 0;
  c.span = DEFAULT_SPAN_COUNTS;
  c.growFrames = 0;
}

void calibrateStraightBaseline() {
  Serial.println("[CALIB] Measuring flat hand baseline (hold hand flat)...");
  for (int f = 0; f < 5; f++) {
#if SINGLE_FINGER_MODE
    if (f != 2) continue;
#endif
    calibrateChannel(f, 40);
    Serial.printf("[CALIB] Finger %d (GPIO %d): base=%d  %s\n", f, flexPins[f],
                  (int)flex[f].baseline, flex[f].healthy ? "OK" : "NO SENSOR / FLOATING -> forced 0%");
  }
}

// One 40 Hz update for one finger. Returns 0..100.
int processFinger(int f) {
  FlexChannel &c = flex[f];
  int spread;
  int raw = readFlexMedian(flexPins[f], spread);
  c.lastRaw = raw;
  c.lastSpread = spread;

  // --- Health gate --------------------------------------------------------
  if (rawLooksHealthy(raw, spread)) {
    c.badFrames = 0;
    if (!c.healthy) {
      // GLITCH FIX: zero on the AVERAGE of the good frames, not one sample.
      if (c.goodFrames == 0) c.rezeroSum = 0;
      c.rezeroSum += raw;
      if (++c.goodFrames >= HEALTH_GOOD_FRAMES) {
        // Sensor just (re)appeared: adopt averaged reading as flat.
        c.healthy = true;
        c.baseline = (float)c.rezeroSum / c.goodFrames;
        c.filtered = 0;
        c.bending = false;
        c.enterFrames = 0;
        Serial.printf("[FLEX] Finger %d sensor detected, auto-zeroed at %d\n", f, (int)c.baseline);
      }
    }
  } else {
    c.goodFrames = 0;
    c.rezeroSum = 0;
    if (c.healthy && ++c.badFrames >= HEALTH_BAD_FRAMES) {
      c.healthy = false;
      Serial.printf("[FLEX] Finger %d sensor lost (raw=%d spread=%d) -> forced 0%%\n", f, raw, spread);
    }
  }
  if (!c.healthy) {
    c.filtered = 0;
    c.bending = false;
    c.enterFrames = 0;
    c.outPct = 0;
    return 0;
  }

  // --- Signed delta + hysteresis -----------------------------------------
  int delta = BEND_DIRECTION * (raw - (int)c.baseline);

  // GLITCH FIX: a short noise burst (BLE radio, wire bump) can push one or two
  // frames over the threshold. Only start bending if it holds for 3 frames.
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

  // Track slow drift only while the finger is confidently straight.
  if (!c.bending && delta < HYST_EXIT_COUNTS) {
    c.baseline += (raw - c.baseline) * BASELINE_TRACK_ALPHA;
  }

  // --- Span learning (only on sustained, plausible readings) -------------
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

void tareAll() {
  calibrateStraightBaseline();
  rollOffset = roll; pitchOffset = pitch; yawOffset = yaw;
  Serial.println("[TARE] Orientation & Flex Sensors Re-Zeroed!");
}

// ----------------------------------------------------------------------------
// 5b. HAPTICS ENGINE (non-blocking: never uses delay())
// ----------------------------------------------------------------------------
// Web app commands (haptics_control.js):
//   {"cmd":"haptic","motor":0..4 or -1 (all),"intensity":0..255,"duration":ms,"pattern":0..4}
//   {"cmd":"stop"}
// Patterns: 0 click, 1 double, 2 alert, 3 ramp, 4 success
const int motorPins[5] = {
  MOTOR_PIN_THUMB, MOTOR_PIN_INDEX, MOTOR_PIN_MIDDLE, MOTOR_PIN_RING, MOTOR_PIN_PINKY
};

struct Motor {
  bool     active    = false;
  uint8_t  intensity = 0;
  uint8_t  pattern   = 0;
  uint32_t start     = 0;
  uint32_t dur       = 0;
  int      duty      = 0;     // what is on the pin right now (0..255)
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
  Serial.println("[HAPTIC] 5 motors ready (GPIO 13,16,17,27,26)");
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

// Level 0..1 for a pattern at fraction f (0..1) of its duration.
float patternLevel(uint8_t pattern, float f) {
  switch (pattern) {
    case 1:  return (f < 0.33f || f >= 0.67f) ? 1.0f : 0.0f;           // double
    case 2:  return ((int)(f * 5.0f) % 2 == 0) ? 1.0f : 0.0f;          // alert: 3 pulses
    case 3:  return f;                                                  // ramp up
    case 4:  return (f < 0.25f) ? 0.6f : (f < 0.45f ? 0.0f : 1.0f);    // success
    default: return 1.0f;                                               // click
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
    // Kick-start: coin motors stall at low duty, so give 20 ms of full power
    // at the start of each "on" stretch (not for ramp, which starts at 0).
    if (duty > 0 && mo.pattern != 3 && t < MOTOR_KICK_MS) duty = MOTOR_MAX_DUTY;
    setMotorDuty(m, duty);
  }
}

// Reads an integer value for "key" from a flat JSON string; def if missing.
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
// 6. SETUP
// ----------------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println("\n=== SMART GLOVE v2.7 (haptics) - ESP32 Core 4.0.0 ===");

  pinMode(TARE_PIN, INPUT_PULLUP);

  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);

  // Attach ADC channels first, THEN enable pull-ups (analogRead clears them).
  for (int f = 0; f < 5; f++) (void)analogRead(flexPins[f]);
  applyFlexPullups();
  delay(20); // let the pull-up / sensor RC settle

  calibrateStraightBaseline();
  detectAndSetupIMU();

  setupHaptics();

  bleSerial.begin(DEVICE_NAME);
  Serial.println("[BLE] Advertising as 'SmartGlove-BLE'");
  Serial.println("[READY] Streaming live!\n");

  lastStreamTime = millis();
  lastImuTime = millis();
  lastDiagnosticTime = millis();
}

// ----------------------------------------------------------------------------
// 7. MAIN LOOP
// ----------------------------------------------------------------------------
void loop() {
  static uint32_t lastTareBtn = 0;
  if (digitalRead(TARE_PIN) == LOW && (millis() - lastTareBtn > 600)) {
    lastTareBtn = millis();
    tareAll();
  }

  // HAPTICS: non-blocking command reader. The web app's BLE commands have no
  // trailing newline, so the old readStringUntil('\n') waited up to 1 s per
  // command (freezing the IMU and stream). Commands now end on '\n' or '}'.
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

  // IMU complementary filter
  float dt = (now - lastImuTime) / 1000.0f;
  if (dt <= 0 || dt > 0.2f) dt = 0.025f;
  lastImuTime = now;

  // IMU FIX: v2.6 only looked for the MPU-6050 once at boot. If it was missed
  // then (loose jumper, slow power-up) or the bus glitched later, rotation
  // stayed dead until a reset. Now: retry detection every 2 s while missing,
  // and re-detect after 10 failed reads in a row.
  static uint32_t lastImuRetry = 0;
  static int imuFailCount = 0;
  if (!mpuActive && (now - lastImuRetry > 2000)) {
    lastImuRetry = now;
    detectAndSetupIMU();
  }

  float ax, ay, az, gx, gy, gz;
  bool imuOk = readMPU(ax, ay, az, gx, gy, gz);
  if (mpuActive && !imuOk) {
    if (++imuFailCount >= 10) {
      Serial.println("[IMU] Lost MPU-6050, re-detecting...");
      mpuActive = false;
      imuFailCount = 0;
      lastImuRetry = 0;
    }
  } else if (imuOk) {
    imuFailCount = 0;
  }
  if (imuOk) {
    if (fabsf(gx) < 0.4f) gx = 0;
    if (fabsf(gy) < 0.4f) gy = 0;
    if (fabsf(gz) < 0.4f) gz = 0;

    float accPitch = atan2f(ay, sqrtf(ax*ax + az*az)) * (180.0f / M_PI);
    float accRoll  = atan2f(-ax, az) * (180.0f / M_PI);

    pitch = 0.95f * (pitch + gy * dt) + 0.05f * accPitch;
    roll  = 0.95f * (roll  + gx * dt) + 0.05f * accRoll;
    yaw   = yaw + gz * dt;
  }

  // 40 Hz cadence
  if (now - lastStreamTime < STREAM_INTERVAL_MS) return;
  lastStreamTime = now;
  seq++;

  int flexVal[5] = {0, 0, 0, 0, 0};

#if SINGLE_FINGER_MODE
  flexVal[2] = processFinger(2);
  #if MIRROR_TO_ALL_FINGERS
  for (int f = 0; f < 5; f++) flexVal[f] = flexVal[2];
  #endif
#else
  for (int f = 0; f < 5; f++) flexVal[f] = processFinger(f);
#endif

  // [0,1]=Thumb, [2,3]=Index, [4,5]=Middle, [6,7]=Ring, [8,9]=Pinky
  int fxOut[10];
  for (int f = 0; f < 5; f++) { fxOut[2*f] = flexVal[f]; fxOut[2*f + 1] = flexVal[f]; }

  // Bitmask of fingers with a healthy sensor (bit0 = thumb ... bit4 = pinky)
  int okMask = 0;
  for (int f = 0; f < 5; f++) if (flex[f].healthy) okMask |= (1 << f);

  int tRoll  = (int)round(roll - rollOffset);
  int tPitch = (int)round(pitch - pitchOffset);
  int tYaw   = (int)round(yaw - yawOffset);
  while (tYaw > 180) tYaw -= 360;  while (tYaw < -180) tYaw += 360;
  while (tRoll > 180) tRoll -= 360; while (tRoll < -180) tRoll += 360;

  int len = snprintf(jsonBuffer, sizeof(jsonBuffer),
    "{\"seq\":%lu,"
    "\"rot\":[%d,%d,%d],"
    "\"imu\":[%d,%d,%d,0.00],"
    "\"fx\":[%d,%d,%d,%d,%d,%d,%d,%d,%d,%d],"
    "\"fok\":%d,"
    "\"fsr\":[0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0],"
    "\"mot\":[%d,%d,%d,%d,%d]}\n",
    (unsigned long)seq, tRoll, tPitch, tYaw, tRoll, tPitch, tYaw,
    fxOut[0], fxOut[1], fxOut[2], fxOut[3], fxOut[4],
    fxOut[5], fxOut[6], fxOut[7], fxOut[8], fxOut[9],
    okMask,
    motors[0].duty, motors[1].duty, motors[2].duty, motors[3].duty, motors[4].duty
  );

  if (len > 0 && len < (int)sizeof(jsonBuffer)) {
    Serial.print(jsonBuffer);
    bleSerial.print(jsonBuffer);
  }

  // Diagnostic every 1 second
  if (now - lastDiagnosticTime > 1000) {
    lastDiagnosticTime = now;
    FlexChannel &m = flex[2];
    Serial.printf("[MIDDLE (GPIO %d)] %s | Bend: %3d%% | ADC: %4d | Spread: %3d | Base: %4d | Delta: %+5d | Span: %4d | IMU R=%3d P=%3d Y=%3d | BLE: %s\n",
      FLEX_PIN_MIDDLE,
      m.healthy ? "OK      " : "NO-SENSOR",
      m.outPct, m.lastRaw, m.lastSpread, (int)m.baseline,
      BEND_DIRECTION * (m.lastRaw - (int)m.baseline), m.span,
      tRoll, tPitch, tYaw,
      bleSerial.isConnected() ? "CONNECTED" : "ADVERTISING"
    );
  }
}