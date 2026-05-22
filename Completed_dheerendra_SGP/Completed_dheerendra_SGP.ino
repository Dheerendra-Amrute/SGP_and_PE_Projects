// =======================================================
// SGP FINAL PROJECT: 4-Zone Smart Distance Relay
// University: Gati Shakti Vishwavidyalaya (GSV)
// Features: Dynamic Voltage Tracking, 4-Zone Protection, 
//           Manual Lockout Reset, and Calibrated Telemetry.
// =======================================================

#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH  128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define OLED_ADDRESS  0x3C
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);

// --- Hardware Pins ---
const int currentPin  = A0;
const int voltagePin  = A1;
const int relayPin    = 12;
const int resetBtnPin = 2;

// --- System Parameters ---
const float shuntResistance     = 6.2;
const float safeSourceResistor  = 26.0;
const float ohmsPerKm           = 1.3;
const float adcResolution       = 5.0 / 1023.0;
const float parasiticResistance = 4.0;

// --- Voltage Divider ---
const float R1 = 8300.0;
const float R2 = 8200.0;
const float voltageDividerRatio = (R1 + R2) / R2;

// --- System State ---
bool isTripped = false;

// --- Fault Record: saved at the moment of trip ---
float faultVoltage  = 0.0;
float faultCurrent  = 0.0;
float faultZ        = 0.0;
float faultDistKm   = 0.0;
byte  faultZone     = 0;      // 1-4

// =======================================================
// OLED: Normal / Pre-trip Live Readings
// =======================================================
void updateDisplay(float voltage, float current, float distKm,
                   float totalZ, const __FlashStringHelper* statusMsg) {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);

  display.setCursor(10, 0);
  display.print(F("SGP 4-Zone Relay"));
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);

  display.setCursor(0, 13);
  display.print(F("V : "));
  if (voltage < 0.5) display.print(F("0.00 V"));
  else { display.print(voltage, 2); display.print(F(" V")); }

  display.setCursor(0, 24);
  display.print(F("I : "));
  display.print(current, 3);
  display.print(F(" A"));

  display.setCursor(0, 35);
  display.print(F("Z : "));
  if (totalZ > 150.0) display.print(F("High Z"));
  else { display.print(totalZ, 1); display.print(F(" Oh")); }

  display.setCursor(0, 46);
  display.print(F("D : "));
  if (totalZ > 85.0) display.print(F("-- km"));
  else { display.print(distKm, 1); display.print(F(" km")); }

  display.drawLine(0, 55, 127, 55, SSD1306_WHITE);
  display.setCursor(0, 57);
  display.print(statusMsg);

  display.display();
}

// =======================================================
// OLED: Lockout Screen — shows fault data captured at trip
// Layout (128x64):
//   Row 0:  "!! LOCKED OUT !!"       (header)
//   Line 9: separator
//   Row 13: "V: X.XXV   I: X.XXXA"
//   Row 24: "Z: XX.X Oh"
//   Row 35: "Fault: XX.X km"
//   Row 46: "Zone X  PRESS RESET"
//   Line 55: separator
//   Row 57: "Press RESET to restore"
// =======================================================
void showLockoutScreen() {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);

  // Header
  display.setCursor(14, 0);
  display.print(F("!! LOCKED OUT !!"));
  display.drawLine(0, 9, 127, 9, SSD1306_WHITE);

  // Fault Voltage
  display.setCursor(0, 13);
  display.print(F("V: "));
  display.print(faultVoltage, 2);
  display.print(F("V"));

  // Fault Current (right-aligned on same row)
  display.setCursor(72, 13);
  display.print(F("I: "));
  display.print(faultCurrent, 3);
  display.print(F("A"));

  // Fault Impedance
  display.setCursor(0, 24);
  display.print(F("Z: "));
  display.print(faultZ, 1);
  display.print(F(" Ohms"));

  // Fault Distance
  display.setCursor(0, 35);
  display.print(F("Fault: "));
  display.print(faultDistKm, 1);
  display.print(F(" km"));

  // Zone
  display.setCursor(0, 46);
  display.print(F("Zone: "));
  display.print(faultZone);

  display.drawLine(0, 55, 127, 55, SSD1306_WHITE);

  // Reset instruction
  display.setCursor(4, 57);
  display.print(F("PRESS RESET BUTTON"));

  display.display();
}

// =======================================================
// OLED: Reset Confirmation Screen
// =======================================================
void showResetScreen() {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(10, 20);
  display.print(F("SYSTEM RESTORED"));
  display.setCursor(20, 36);
  display.print(F("Breaker CLOSED"));
  display.display();
  delay(1500);
}

void setup() {
  Serial.begin(9600);
  pinMode(relayPin, OUTPUT);
  pinMode(resetBtnPin, INPUT_PULLUP);
  digitalWrite(relayPin, LOW);

  Wire.begin();
  if (!display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS)) {
    Serial.println(F("OLED not found! Check wiring."));
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(10, 10);
    display.print(F("SGP Smart Relay"));
    display.setCursor(22, 24);
    display.print(F("GSV University"));
    display.setCursor(16, 40);
    display.print(F("4-Zone Distance"));
    display.setCursor(28, 52);
    display.print(F("Protection"));
    display.display();
  }

  Serial.println(F("SGP Smart Relay Online..."));
  Serial.println(F("V_Grid | I_Line | Z_Apparent | Distance | Status"));
  delay(2000);

  display.clearDisplay();
  display.display();
}

void loop() {
  // =====================================================
  // MODE 1: LOCKED OUT (ANSI 86 Logic)
  // =====================================================
  if (isTripped == true) {
    static unsigned long lastLockMsg = 0;
    if (millis() - lastLockMsg > 1000) {
      // Serial monitor still shows fault data
      Serial.print(F("LOCKED OUT | Fault V: "));
      Serial.print(faultVoltage, 2);
      Serial.print(F("V | I: "));
      Serial.print(faultCurrent, 3);
      Serial.print(F("A | Z: "));
      Serial.print(faultZ, 1);
      Serial.print(F(" Ohm | Dist: "));
      Serial.print(faultDistKm, 1);
      Serial.print(F(" km | Zone: "));
      Serial.print(faultZone);
      Serial.println(F(" | *** PRESS RESET ***"));
      lastLockMsg = millis();

      // OLED shows full fault record
      showLockoutScreen();
    }

    if (digitalRead(resetBtnPin) == LOW) {
      delay(50);
      if (digitalRead(resetBtnPin) == LOW) {
        digitalWrite(relayPin, LOW);
        isTripped = false;
        Serial.println(F(">>> MANUAL RESET: SYSTEM RESTORED <<<"));
        showResetScreen();
        delay(1000);
      }
    }
    return;
  }

  // =====================================================
  // MODE 2: SENSOR PROCESSING
  // =====================================================
  long rawISum = 0;
  long rawVSum = 0;
  for (int i = 0; i < 50; i++) {
    rawISum += analogRead(currentPin);
    rawVSum += analogRead(voltagePin);
    delay(2);
  }
  float avgRawI = rawISum / 50.0;
  float avgRawV = rawVSum / 50.0;

  float liveGridVoltage = (avgRawV * adcResolution) * voltageDividerRatio;
  if (liveGridVoltage < 0.5) liveGridVoltage = 0.0;

  float current = 0.0;
  float shuntVoltage = avgRawI * adcResolution;
  if (shuntVoltage > 0.02) current = shuntVoltage / shuntResistance;

  float totalZ = 999.0;
  if (current > 0.01 && liveGridVoltage > 0.5) totalZ = liveGridVoltage / current;

  float fixedR = safeSourceResistor + shuntResistance + parasiticResistance;
  float lineR  = totalZ - fixedR;
  if (lineR < 0.0) lineR = 0.0;
  float distKm = lineR / ohmsPerKm;

  // =====================================================
  // MODE 3: SERIAL TELEMETRY
  // =====================================================
  Serial.print(liveGridVoltage, 2); Serial.print(F("V | "));
  Serial.print(current, 3);        Serial.print(F("A | "));

  if (totalZ > 150.0) Serial.print(F("High Z | "));
  else { Serial.print(totalZ, 1);  Serial.print(F(" Ohm | ")); }

  if (totalZ > 85.0) Serial.print(F("0.0 km | "));
  else { Serial.print(distKm, 1);  Serial.print(F(" km | ")); }

  // =====================================================
  // MODE 4: 4-ZONE PROTECTION LOGIC
  // =====================================================
  if (totalZ < 85.0) {

    // --- Save fault snapshot before tripping ---
    faultVoltage = liveGridVoltage;
    faultCurrent = current;
    faultZ       = totalZ;
    faultDistKm  = distKm;

    if (distKm <= 5.0) {
      faultZone = 1;
      updateDisplay(liveGridVoltage, current, distKm, totalZ, F("TRIP: ZONE 1 INST"));
      digitalWrite(relayPin, HIGH);
      Serial.println(F("TRIPPED: ZONE 1 (INSTANT)"));
      isTripped = true;
    }
    else if (distKm > 5.0 && distKm <= 15.0) {
      faultZone = 2;
      updateDisplay(liveGridVoltage, current, distKm, totalZ, F("TRIP: ZONE 2 0.5s"));
      delay(500);
      digitalWrite(relayPin, HIGH);
      Serial.println(F("TRIPPED: ZONE 2 (0.5s)"));
      isTripped = true;
    }
    else if (distKm > 15.0 && distKm <= 25.0) {
      faultZone = 3;
      updateDisplay(liveGridVoltage, current, distKm, totalZ, F("TRIP: ZONE 3 1.0s"));
      delay(1000);
      digitalWrite(relayPin, HIGH);
      Serial.println(F("TRIPPED: ZONE 3 (1.0s)"));
      isTripped = true;
    }
    else if (distKm > 25.0 && distKm <= 35.0) {
      faultZone = 4;
      updateDisplay(liveGridVoltage, current, distKm, totalZ, F("TRIP: ZONE 4 1.5s"));
      delay(1500);
      digitalWrite(relayPin, HIGH);
      Serial.println(F("TRIPPED: ZONE 4 (1.5s)"));
      isTripped = true;
    }
  }
  else {
    updateDisplay(liveGridVoltage, current, distKm, totalZ, F("*** NORMAL ***"));
    Serial.println(F("NORMAL"));
  }

  delay(200);
}
