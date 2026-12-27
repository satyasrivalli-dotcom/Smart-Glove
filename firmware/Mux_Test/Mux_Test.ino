// ============================================================================
// SMART GLOVE — CD74HC4067 MUX + FLEX SENSOR TEST BENCH
// Board: ESP32 Dev Module (or ESP32-WROOM-32)
// Baud Rate: 115200
// ============================================================================
//
// 1. MULTIPLEXER -> ESP32 WIRING:
// CD74HC4067 Pin    -> ESP32 Pin
// ----------------------------------------------------------------------------
// VCC               -> 3V3 (3.3V power rail)
// GND               -> GND (ground rail)
// EN (Enable)       -> GND (Active LOW — MUST be tied to GND!)
// S0                -> D18 (GPIO 18)
// S1                -> D19 (GPIO 19)
// S2                -> D23 (GPIO 23)
// S3                -> D5  (GPIO 5)
// SIG (Signal)      -> D34 (GPIO 34 / ADC1_CH6)
//
// 2. FLEX SENSOR -> MUX WIRING (Voltage Divider):
// Flex sensor has 2 pins/legs (reversible, no polarity):
// - Leg 1           -> ESP32 3V3
// - Leg 2           -> Junction row on breadboard
// From that junction row:
//   - Wire to       -> MUX Channel C0 (or C1..C15)
//   - 10kΩ Resistor -> ESP32 GND
// ============================================================================

#include <Arduino.h>

// MUX Address Pins
#define MUX_PIN_S0   18
#define MUX_PIN_S1   19
#define MUX_PIN_S2   23
#define MUX_PIN_S3   5

// MUX Analog Input Pin (ESP32 ADC1)
#define MUX1_SIG_PIN 34
#define MUX2_SIG_PIN 35

#define MUX_SETTLE_US 25

enum TestMode {
  MODE_SCAN_ALL,    // 16-channel overview table
  MODE_FLEX_TEST    // Focused live flex sensor testing with % bend & calibration
};

TestMode currentMode = MODE_FLEX_TEST; // Default to focused flex sensor test!
int activeChannel = 0;                 // Channel where flex sensor is plugged in (default: C0)

// Flex Sensor Calibration
int adcStraight = 2300; // Baseline when finger/sensor is completely straight
int adcClosed   = 1500; // Baseline when finger/sensor is completely bent
float flexFiltered = 0.0f;

uint32_t lastDisplayTime = 0;
uint32_t displayInterval = 60; // 60 ms for smooth live flex response (~16 Hz)

void setMuxChannel(uint8_t channel) {
  digitalWrite(MUX_PIN_S0, (channel & 0x01) ? HIGH : LOW);
  digitalWrite(MUX_PIN_S1, (channel & 0x02) ? HIGH : LOW);
  digitalWrite(MUX_PIN_S2, (channel & 0x04) ? HIGH : LOW);
  digitalWrite(MUX_PIN_S3, (channel & 0x08) ? HIGH : LOW);
  delayMicroseconds(MUX_SETTLE_US);
}

uint16_t readAnalogAveraged(uint8_t pin, uint8_t samples = 4) {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < samples; i++) {
    sum += analogRead(pin);
    delayMicroseconds(5);
  }
  return (uint16_t)(sum / samples);
}

float adcToVolts(uint16_t adc) {
  return (adc / 4095.0f) * 3.3f;
}

String makeBar(int percent, int barWidth = 20) {
  int filled = (percent * barWidth) / 100;
  if (filled > barWidth) filled = barWidth;
  if (filled < 0) filled = 0;
  String bar = "[";
  for (int i = 0; i < barWidth; i++) {
    if (i < filled) bar += "=";
    else bar += " ";
  }
  bar += "]";
  return bar;
}

void calibrateStraight() {
  Serial.printf("\n[CALIB] Hold Flex Sensor on CH %d completely FLAT/STRAIGHT...\n", activeChannel);
  setMuxChannel(activeChannel);
  delay(100);
  long sum = 0;
  for (int i = 0; i < 30; i++) {
    sum += readAnalogAveraged(MUX1_SIG_PIN, 4);
    delay(10);
  }
  adcStraight = sum / 30;
  if (adcStraight < 50) adcStraight = 50;
  Serial.printf(">>> STRAIGHT BASELINE LOCKED: %d (%.2fV)\n\n", adcStraight, adcToVolts(adcStraight));
}

void calibrateClosed() {
  Serial.printf("\n[CALIB] Hold Flex Sensor on CH %d completely BENT/CLOSED...\n", activeChannel);
  setMuxChannel(activeChannel);
  delay(100);
  long sum = 0;
  for (int i = 0; i < 30; i++) {
    sum += readAnalogAveraged(MUX1_SIG_PIN, 4);
    delay(10);
  }
  adcClosed = sum / 30;
  if (adcClosed < 50) adcClosed = 50;
  Serial.printf(">>> BENT BASELINE LOCKED: %d (%.2fV)\n\n", adcClosed, adcToVolts(adcClosed));
}

void printHelp() {
  Serial.println(F("\n========================================================"));
  Serial.println(F("        CD74HC4067 MUX + FLEX SENSOR TEST MENU          "));
  Serial.println(F("========================================================"));
  Serial.println(F(" COMMANDS (Type into Serial Monitor):"));
  Serial.println(F("   0 to 15      : Select which channel your flex sensor is on"));
  Serial.println(F("   flat         : Calibrate current position as 0% (Straight)"));
  Serial.println(F("   bend         : Calibrate current position as 100% (Bent)"));
  Serial.println(F("   scan         : View all 16 channels in a live table"));
  Serial.println(F("   flex         : Return to focused live flex sensor testing"));
  Serial.println(F("   pin          : View the breadboard wiring diagram"));
  Serial.println(F("   ?            : Show this menu"));
  Serial.println(F("========================================================\n"));
}

void printWiring() {
  Serial.println(F("\n================ BREADBOARD WIRING GUIDE ================"));
  Serial.println(F("1. MULTIPLEXER (CD74HC4067) -> ESP32:"));
  Serial.println(F("   VCC  -> ESP32 3V3"));
  Serial.println(F("   GND  -> ESP32 GND"));
  Serial.println(F("   EN   -> ESP32 GND  (Active LOW! Don't leave floating)"));
  Serial.println(F("   S0   -> ESP32 D18"));
  Serial.println(F("   S1   -> ESP32 D19"));
  Serial.println(F("   S2   -> ESP32 D23"));
  Serial.println(F("   S3   -> ESP32 D5"));
  Serial.println(F("   SIG  -> ESP32 D34"));
  Serial.println(F(""));
  Serial.println(F("2. FLEX SENSOR VOLTAGE DIVIDER:"));
  Serial.println(F("   - Flex Leg 1 -> ESP32 3V3"));
  Serial.println(F("   - Flex Leg 2 -> Junction row on breadboard"));
  Serial.println(F("   From that junction row:"));
  Serial.println(F("     * Jumper wire -> MUX C0 (Channel 0)"));
  Serial.println(F("     * 10kΩ resistor leg 1"));
  Serial.println(F("   - 10kΩ resistor leg 2 -> ESP32 GND"));
  Serial.println(F("========================================================\n"));
}

void processCommand(String cmd) {
  cmd.trim();
  cmd.toLowerCase();
  if (cmd.length() == 0) return;

  if (cmd == "?" || cmd == "help") {
    printHelp();
  } else if (cmd == "pin" || cmd == "wiring") {
    printWiring();
  } else if (cmd == "flat" || cmd == "straight" || cmd == "open") {
    calibrateStraight();
  } else if (cmd == "bend" || cmd == "closed") {
    calibrateClosed();
  } else if (cmd == "scan" || cmd == "all") {
    currentMode = MODE_SCAN_ALL;
    displayInterval = 600;
    Serial.println(F("\n[MODE] Switched to 16-channel SCAN table. Type 'flex' to return.\n"));
  } else if (cmd == "flex") {
    currentMode = MODE_FLEX_TEST;
    displayInterval = 60;
    Serial.printf("\n[MODE] Live Flex Testing on Channel C%d.\n\n", activeChannel);
  } else {
    int ch = cmd.toInt();
    if (cmd == "0" || ch > 0) {
      if (ch >= 0 && ch <= 15) {
        activeChannel = ch;
        currentMode = MODE_FLEX_TEST;
        displayInterval = 60;
        Serial.printf("\n[CHANNEL] Flex sensor set to Channel C%d.\n", activeChannel);
        Serial.println(F("Type 'flat' to calibrate straight, 'bend' to calibrate bent.\n"));
      } else {
        Serial.println(F("Invalid channel. Enter a number between 0 and 15."));
      }
    } else {
      Serial.printf("Unknown command '%s'. Type '?' for help.\n", cmd.c_str());
    }
  }
}

void setup() {
  Serial.begin(115200);
  delay(500);

  // Configure address selector pins
  pinMode(MUX_PIN_S0, OUTPUT);
  pinMode(MUX_PIN_S1, OUTPUT);
  pinMode(MUX_PIN_S2, OUTPUT);
  pinMode(MUX_PIN_S3, OUTPUT);

  digitalWrite(MUX_PIN_S0, LOW);
  digitalWrite(MUX_PIN_S1, LOW);
  digitalWrite(MUX_PIN_S2, LOW);
  digitalWrite(MUX_PIN_S3, LOW);

  // Configure ESP32 ADC
  analogReadResolution(12);
  analogSetAttenuation(ADC_11db);
  pinMode(MUX1_SIG_PIN, INPUT);

  Serial.println(F("\n\n########################################################"));
  Serial.println(F("#      SMART GLOVE: MULTIPLEXER + FLEX SENSOR TEST     #"));
  Serial.println(F("########################################################"));
  printWiring();
  printHelp();

  Serial.printf("[INIT] Starting live test on MUX Channel C%d (SIG -> D34)...\n\n", activeChannel);
  lastDisplayTime = millis();
}

void loop() {
  if (Serial.available() > 0) {
    String cmd = Serial.readStringUntil('\n');
    processCommand(cmd);
  }

  uint32_t now = millis();
  if (now - lastDisplayTime < displayInterval) return;
  lastDisplayTime = now;

  if (currentMode == MODE_FLEX_TEST) {
    // ------------------------------------------------------------------------
    // FOCUSED LIVE FLEX SENSOR TEST
    // ------------------------------------------------------------------------
    setMuxChannel(activeChannel);
    uint16_t rawAdc = readAnalogAveraged(MUX1_SIG_PIN, 5);
    float volts = adcToVolts(rawAdc);

    // Calculate bend percentage based on calibrated straight & closed values
    float pct = 0.0f;
    if (adcStraight != adcClosed) {
      pct = ((float)(rawAdc - adcStraight) / (float)(adcClosed - adcStraight)) * 100.0f;
    }
    pct = constrain(pct, 0.0f, 100.0f);

    // Smooth filter
    flexFiltered = 0.65f * flexFiltered + 0.35f * pct;
    int bendInt = (int)round(flexFiltered);

    String bar = makeBar(bendInt, 20);

    // Check for diagnostic status
    const char *statusNote = "OK (Live)";
    if (rawAdc < 40) {
      statusNote = "⚠️ READING ~0! Check: Is EN pin grounded? Is 3V3 connected?";
    } else if (rawAdc > 4050) {
      statusNote = "⚠️ READING ~4095! Check: Is 10k resistor grounded?";
    }

    Serial.printf("[CH C%02d] ADC: %4d (%4.2fV) | Bend: %3d%% %s | %s\n",
      activeChannel, rawAdc, volts, bendInt, bar.c_str(), statusNote);

  } else {
    // ------------------------------------------------------------------------
    // 16-CHANNEL OVERVIEW SCAN
    // ------------------------------------------------------------------------
    uint16_t chVals[16];
    for (uint8_t c = 0; c < 16; c++) {
      setMuxChannel(c);
      chVals[c] = readAnalogAveraged(MUX1_SIG_PIN, 3);
    }

    Serial.println(F("\n----------- [16-CHANNEL MUX SCAN OVERVIEW] -----------"));
    Serial.println(F(" CH   | ADC Value | Voltage | Level"));
    Serial.println(F("------+-----------+---------+-----------------------------"));
    for (uint8_t c = 0; c < 16; c++) {
      float v = adcToVolts(chVals[c]);
      int miniPct = (chVals[c] * 100) / 4095;
      String b = makeBar(miniPct, 15);
      const char *marker = (c == activeChannel) ? " <-- ACTIVE FLEX" : "";
      Serial.printf(" C%02d  |  %4d     |  %4.2fV  | %s%s\n", c, chVals[c], v, b.c_str(), marker);
    }
    Serial.println(F("------------------------------------------------------"));
    Serial.println(F("Tip: Type 'flex' for live bend graph, or '0'-'15' to change channel."));
  }
}
