// SmartGlove hardware test (breadboard / perfboard)
// Same pins as the KiCad PCB.
// Open Serial Monitor at 115200 and type a number, then Enter:
//   1 = LED blink     2 = motors one by one     3 = flex/FSR direct
//   4 = I2C scan      5 = IMU readings           6 = mux scan (both muxes)

#include <Wire.h>

// ---- Pins (same as PCB) ----
const int LED_PIN   = 2;
const int MOTOR[5]  = {25, 26, 27, 14, 13};   // ULN 1B..5B
const int FLEX_SIG  = 34;                      // flex mux SIG (or single flex)
const int FSR_SIG   = 35;                      // FSR mux SIG (or single FSR)
const int MUX_S[4]  = {18, 19, 23, 5};         // S0..S3, shared by both muxes
const int SDA_PIN   = 21;
const int SCL_PIN   = 22;

const int MOTOR_DUTY = 190;   // 3V motors on 5V: keep at or below 190

void printMenu() {
  Serial.println();
  Serial.println("==== SmartGlove HW test ====");
  Serial.println("1 LED   2 Motors   3 Flex/FSR direct");
  Serial.println("4 I2C scan   5 IMU   6 Mux scan");
  Serial.println("Type a number and press Enter:");
}

void testLED() {
  Serial.println("[LED] blinking 5 times on GPIO2");
  for (int i = 0; i < 5; i++) {
    digitalWrite(LED_PIN, HIGH); delay(400);
    digitalWrite(LED_PIN, LOW);  delay(400);
  }
  Serial.println("[LED] done. Did it blink?");
}

void testMotors() {
  for (int m = 0; m < 5; m++) {
    Serial.printf("[MOTOR] motor %d (GPIO%d) ON for 1 s\n", m + 1, MOTOR[m]);
    ledcWrite(MOTOR[m], 255); delay(20);        // short kick to start
    ledcWrite(MOTOR[m], MOTOR_DUTY); delay(1000);
    ledcWrite(MOTOR[m], 0); delay(500);
  }
  Serial.println("[MOTOR] done. Did each motor buzz on its own?");
}

void testDirect() {
  Serial.println("[ANALOG] 10 s of readings. Bend flex / press FSR.");
  unsigned long t0 = millis();
  while (millis() - t0 < 10000) {
    Serial.printf("FLEX(GPIO34)=%4d   FSR(GPIO35)=%4d\n",
                  analogRead(FLEX_SIG), analogRead(FSR_SIG));
    delay(250);
  }
}

void testI2C() {
  Serial.println("[I2C] scanning...");
  int found = 0;
  for (byte a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.printf("  found device at 0x%02X", a);
      if (a == 0x68) Serial.print("  (IMU 1, AD0 = GND)");
      if (a == 0x69) Serial.print("  (IMU 2, AD0 = 3.3V)");
      Serial.println();
      found++;
    }
  }
  if (!found) Serial.println("  nothing found: check VCC, GND, SDA=D21, SCL=D22");
}

bool imuWake(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x6B); Wire.write(0);              // wake up MPU-6050
  return Wire.endTransmission() == 0;
}

void imuRead(byte addr) {
  Wire.beginTransmission(addr);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) { Serial.printf("  0x%02X: no reply\n", addr); return; }
  Wire.requestFrom((int)addr, 6);
  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Serial.printf("  0x%02X  ax=%6d  ay=%6d  az=%6d\n", addr, ax, ay, az);
}

void testIMU() {
  bool i1 = imuWake(0x68), i2 = imuWake(0x69);
  Serial.printf("[IMU] IMU1 %s, IMU2 %s. 10 s of readings, tilt the sensors.\n",
                i1 ? "OK" : "missing", i2 ? "OK" : "missing");
  unsigned long t0 = millis();
  while (millis() - t0 < 10000) {
    if (i1) imuRead(0x68);
    if (i2) imuRead(0x69);
    delay(300);
  }
}

void muxSelect(int ch) {
  for (int b = 0; b < 4; b++) digitalWrite(MUX_S[b], (ch >> b) & 1);
  delayMicroseconds(100);                       // let the signal settle
}

void testMux() {
  Serial.println("[MUX] 5 scans. CH = channel, FLEX = flex mux, FSR = FSR mux");
  for (int scan = 0; scan < 5; scan++) {
    Serial.println("CH   FLEX   FSR");
    for (int ch = 0; ch < 16; ch++) {
      muxSelect(ch);
      analogRead(FLEX_SIG);                     // throw away first reading
      int f = analogRead(FLEX_SIG);
      analogRead(FSR_SIG);
      int p = analogRead(FSR_SIG);
      Serial.printf("%2d   %4d   %4d\n", ch, f, p);
    }
    Serial.println("----");
    delay(1500);
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);
  pinMode(LED_PIN, OUTPUT);
  for (int m = 0; m < 5; m++) { ledcAttach(MOTOR[m], 20000, 8); ledcWrite(MOTOR[m], 0); }
  for (int b = 0; b < 4; b++) { pinMode(MUX_S[b], OUTPUT); digitalWrite(MUX_S[b], LOW); }
  analogReadResolution(12);
  Wire.begin(SDA_PIN, SCL_PIN);
  printMenu();
}

void loop() {
  if (!Serial.available()) return;
  char c = Serial.read();
  if (c == '\n' || c == '\r' || c == ' ') return;
  switch (c) {
    case '1': testLED(); break;
    case '2': testMotors(); break;
    case '3': testDirect(); break;
    case '4': testI2C(); break;
    case '5': testIMU(); break;
    case '6': testMux(); break;
    default: Serial.println("Unknown option");
  }
  printMenu();
}
