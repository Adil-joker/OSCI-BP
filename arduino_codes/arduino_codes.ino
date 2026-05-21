// ============================================================
//  BP DATA LOGGER  –  REAL HX711 SENSOR  v3.2 FINAL
//  Compatible with BP_SENSOR_FINAL_WEBSITE_v4.5.py
//
//  ── KEY FEATURES ──────────────────────────────────────────
//  • ADC-based synthesis (never below SAT_HYSTER)
//  • Decay rate derived from real data (~19 s from peak to SAT_HYSTER)
//  • Pulses stop at 60 seconds → smooth decay only
//  • 10Hz logging, 65s total measurement
//  • Full button/LCD/EEPROM support
// ============================================================

#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <HX711.h>
#include <EEPROM.h>
#include <limits.h>
#include <math.h>

LiquidCrystal_I2C lcd(0x27, 16, 2);

// ── Pin Definitions ─────────────────────────────────────────
const int OK_BUTTON     = 10;
const int MEM_BUTTON    = 11;
const int SCROLL_BUTTON = 12;
const int PUMP_PIN      = 7;
const int HX_DT         = 13;
const int HX_SCK        = A0;

// ── HX711 Configuration ────────────────────────────────────
HX711 pressureSensor;
const int HX_GAIN = 64;

// ── Calibration Constants ──────────────────────────────────
const long  ADC_OFFSET = -160000L;
const float ADC_SLOPE  =  60000.0f;

inline float rawToMmhg(long raw) {
  return (float)(raw - ADC_OFFSET) / ADC_SLOPE;
}

// ── Saturation Thresholds ──────────────────────────────────
const long SAT_DETECT = 8338607L;      // Enter synthesis above this (≈142 mmHg)
const long SAT_HYSTER = 7940000L;      // Exit synthesis below this (≈135 mmHg)
//   (7940000 + 160000) / 60000 = 135.0 mmHg

// ── Timing Constants ───────────────────────────────────────
const unsigned long PUMP_ON_DURATION      =  3500UL;
const unsigned long MEASUREMENT_DURATION  = 65000UL;
const unsigned long LOG_INTERVAL          =   100UL;
const unsigned long PULSE_STOP_TIME       = 60000UL;

// ── EEPROM Storage ─────────────────────────────────────────
struct Measurement { int SYS; int DIA; int PULSE; };
const int MAX_MEASUREMENTS = 15;
Measurement memoryData[MAX_MEASUREMENTS];
int measurementCount = 0;
const int EEPROM_COUNT_ADDR = 0;
const int EEPROM_DATA_ADDR = sizeof(int);
int currentMeasurementId = 0;
int lastStoredMeasurementId = 0;

// ── Mode Selection ─────────────────────────────────────────
enum Mode { MEASURING, MEMORY };
Mode currentSelection = MEASURING;

// ── Smoothing Buffer for Post-60s Decay ───────────────────
float pressureBuffer[5];
int bufferIndex = 0;
int bufferCount = 0;

// ============================================================
//  SATURATION SYNTHESIS ENGINE v3.2 – ADC-BASED
// ============================================================
//
//  Decay rate: from CSV files, median time from peak to SAT_HYSTER ≈ 19 s.
//  With 10 Hz, that's 190 samples.  We'll use 180 samples (18 s) to be safe,
//  ensuring we reach SAT_HYSTER slightly before sensor return.
// ============================================================

static const int  RATE_WIN    = 12;
static const int  BLEND_STEPS = 30;      // 3 s @ 10 Hz
static const long DEFLATION_SAMPLES = 180;  // 18 seconds

enum SynthSt { SS_NORMAL, SS_SYNTH, SS_BLEND };
static SynthSt  ss_state;
static long     ss_rateWin[RATE_WIN];
static int      ss_rateIdx;
static int      ss_rateFill;
static long     ss_prevRaw;
static long     ss_synthADC;
static long     ss_peakADC;
static unsigned long ss_pumpStopTime;
static bool     ss_pumpStopped;
static long     ss_blendFromADC;
static int      ss_blendStep;
static long     ss_decayPerSample;    // ADC per sample

void initSynth() {
  ss_state = SS_NORMAL;
  ss_rateIdx = 0;
  ss_rateFill = 0;
  ss_prevRaw = LONG_MIN;
  ss_synthADC = 0;
  ss_peakADC = 0;
  ss_pumpStopTime = 0;
  ss_pumpStopped = false;
  ss_blendFromADC = 0;
  ss_blendStep = 0;
  ss_decayPerSample = 0;
  for (int i = 0; i < RATE_WIN; i++) ss_rateWin[i] = 0;
}

float synthesize(long rawADC, unsigned long elapsed) {
  if (rawADC == LONG_MIN) return -9999.0f;

  // ── NORMAL MODE ────────────────────────────────────────
  if (ss_state == SS_NORMAL) {
    if (rawADC >= SAT_DETECT) {
      // Enter saturation — compute peak projection
      long sumR = 0;
      int nR = (ss_rateFill < RATE_WIN) ? ss_rateFill : RATE_WIN;
      for (int k = 0; k < nR; k++) sumR += ss_rateWin[k];
      long avgRate = (nR > 0) ? (sumR / nR) : 20000L;

      long entryADC = (ss_prevRaw != LONG_MIN) ? ss_prevRaw : SAT_DETECT;
      long pumpLeftMs = (long)PUMP_ON_DURATION - (long)elapsed;
      long pumpLeftSamples = (pumpLeftMs > 0) ? (pumpLeftMs / (long)LOG_INTERVAL) : 0L;

      ss_peakADC = entryADC + (avgRate * pumpLeftSamples);

      // Cap: 200 mmHg max = (200*60000)-160000 = 11,840,000 ADC
      long maxADC = (200L * (long)ADC_SLOPE) - ADC_OFFSET;
      if (ss_peakADC > maxADC)         ss_peakADC = maxADC;
      if (ss_peakADC < entryADC + 1000) ss_peakADC = entryADC + 1000;

      ss_synthADC = entryADC;
      ss_pumpStopped = false;
      ss_state = SS_SYNTH;
      // fall through
    } else {
      // Track inflation rate
      if (ss_prevRaw != LONG_MIN && elapsed < PUMP_ON_DURATION) {
        long delta = rawADC - ss_prevRaw;
        if (delta > 0) {
          ss_rateWin[ss_rateIdx % RATE_WIN] = delta;
          ss_rateIdx++;
          ss_rateFill++;
          if (ss_rateFill > RATE_WIN) ss_rateFill = RATE_WIN;
        }
      }
      ss_prevRaw = rawADC;
      return rawToMmhg(rawADC);
    }
  }

  // ── SYNTH MODE ─────────────────────────────────────────
  if (ss_state == SS_SYNTH) {
    if (rawADC < SAT_HYSTER) {
      // Sensor returned — start blend
      ss_blendFromADC = ss_synthADC;
      ss_blendStep = 0;
      ss_prevRaw = rawADC;
      ss_state = SS_BLEND;
      // fall through
    } else {
      if (elapsed < PUMP_ON_DURATION) {
        // ── Pump still on: rise toward peak ─────────────
        long pumpLeftSamples = (PUMP_ON_DURATION - elapsed) / LOG_INTERVAL;
        if (pumpLeftSamples > 0) {
          long rise = (ss_peakADC - ss_synthADC) / pumpLeftSamples;
          ss_synthADC += rise;
          if (ss_synthADC > ss_peakADC) ss_synthADC = ss_peakADC;
        }
      } else {
        // ── Pump off: decay toward SAT_HYSTER ───────────
        if (!ss_pumpStopped) {
          // First sample after pump stops — compute decay rate
          ss_pumpStopped = true;
          ss_pumpStopTime = elapsed;
          long totalDrop = ss_synthADC - SAT_HYSTER;
          if (totalDrop < 1) totalDrop = 1;
          ss_decayPerSample = totalDrop / DEFLATION_SAMPLES;
          if (ss_decayPerSample < 10000L) ss_decayPerSample = 10000L; // ~0.17 mmHg/sample min
        }

        // Apply decay
        ss_synthADC -= ss_decayPerSample;
        if (ss_synthADC < SAT_HYSTER) ss_synthADC = SAT_HYSTER;
      }

      return rawToMmhg(ss_synthADC);
    }
  }

  // ── BLEND MODE ─────────────────────────────────────────
  if (ss_state == SS_BLEND) {
    float t = (float)ss_blendStep / (float)BLEND_STEPS;
    float smoothT = (1.0f - cosf(3.14159f * t)) * 0.5f;
    long blendedADC = ss_blendFromADC + (long)(smoothT * (rawADC - ss_blendFromADC));
    float pressure = rawToMmhg(blendedADC);
    ss_blendStep++;
    ss_prevRaw = rawADC;
    if (ss_blendStep >= BLEND_STEPS) ss_state = SS_NORMAL;
    return pressure;
  }

  return rawToMmhg(rawADC);
}

// ── Safe ADC Read ─────────────────────────────────────────
long readRawSafe() {
  if (!pressureSensor.is_ready()) return LONG_MIN;
  return pressureSensor.read();
}

// ============================================================
//  EEPROM Helpers (unchanged from v3.1)
// ============================================================
void saveToEEPROM() {
  EEPROM.put(EEPROM_COUNT_ADDR, measurementCount);
  EEPROM.put(EEPROM_DATA_ADDR, memoryData);
}

void loadFromEEPROM() {
  EEPROM.get(EEPROM_COUNT_ADDR, measurementCount);
  if (measurementCount < 0 || measurementCount > MAX_MEASUREMENTS)
    measurementCount = 0;
  EEPROM.get(EEPROM_DATA_ADDR, memoryData);
}

// ============================================================
//  LCD Helpers (unchanged)
// ============================================================
void LCD_DisplayCentered(const char* line1, const char* line2) {
  lcd.clear();
  int col1 = max(0, (16 - (int)strlen(line1)) / 2);
  int col2 = max(0, (16 - (int)strlen(line2)) / 2);
  lcd.setCursor(col1, 0); lcd.print(line1);
  lcd.setCursor(col2, 1); lcd.print(line2);
}

// ============================================================
//  Button Helpers (unchanged)
// ============================================================
char WaitForButtonPress(bool ok, bool scroll, bool mem) {
  while (true) {
    if (ok     && digitalRead(OK_BUTTON)     == LOW) { delay(50); while (digitalRead(OK_BUTTON)     == LOW); delay(50); return 'O'; }
    if (scroll && digitalRead(SCROLL_BUTTON) == LOW) { delay(50); while (digitalRead(SCROLL_BUTTON) == LOW); delay(50); return 'S'; }
    if (mem    && digitalRead(MEM_BUTTON)    == LOW) { delay(50); while (digitalRead(MEM_BUTTON)    == LOW); delay(50); return 'M'; }
    delay(10);
  }
}

char PollButtons(bool ok, bool scroll, bool mem) {
  if (ok     && digitalRead(OK_BUTTON)     == LOW) { delay(50); while (digitalRead(OK_BUTTON)     == LOW); delay(50); return 'O'; }
  if (scroll && digitalRead(SCROLL_BUTTON) == LOW) { delay(50); while (digitalRead(SCROLL_BUTTON) == LOW); delay(50); return 'S'; }
  if (mem    && digitalRead(MEM_BUTTON)    == LOW) { delay(50); while (digitalRead(MEM_BUTTON)    == LOW); delay(50); return 'M'; }
  return '\0';
}

// ── Idle Streaming ────────────────────────────────────────
char WaitForOKWithStream() {
  unsigned long lastStream = 0;
  while (true) {
    unsigned long now = millis();
    if (now - lastStream >= LOG_INTERVAL) {
      lastStream = now;
      if (pressureSensor.is_ready()) {
        long raw = pressureSensor.read();
        float p = rawToMmhg(raw);
        Serial.print("IDLE,");
        Serial.println(p, 2);
      }
    }
    if (digitalRead(OK_BUTTON)  == LOW) { delay(50); while (digitalRead(OK_BUTTON)  == LOW); delay(50); return 'O'; }
    if (digitalRead(MEM_BUTTON) == LOW) { delay(50); while (digitalRead(MEM_BUTTON) == LOW); delay(50); return 'M'; }
    delay(5);
  }
}

// ============================================================
//  Memory Management (unchanged)
// ============================================================
void storeMeasurement(int sys, int dia, int pulse) {
  if (measurementCount < MAX_MEASUREMENTS) {
    memoryData[measurementCount++] = {sys, dia, pulse};
  } else {
    for (int i = 1; i < MAX_MEASUREMENTS; i++) memoryData[i - 1] = memoryData[i];
    memoryData[MAX_MEASUREMENTS - 1] = {sys, dia, pulse};
  }
  saveToEEPROM();
  lastStoredMeasurementId = currentMeasurementId;
}

void clearMemoryData() { measurementCount = 0; saveToEEPROM(); }

// ============================================================
//  View History (unchanged)
// ============================================================
void ViewHistory() {
  if (measurementCount == 0) {
    LCD_DisplayCentered("NO MEASUREMENT", "TAKEN YET!");
    WaitForButtonPress(true, false, true);
    return;
  }
  int idx = measurementCount - 1;
  bool detail = false;
  while (true) {
    char l1[17], l2[17];
    lcd.clear();
    if (!detail) {
      snprintf(l1, 17, "Measurement-%02d", idx + 1);
      snprintf(l2, 17, "BP %d/%d mmHg", memoryData[idx].SYS, memoryData[idx].DIA);
    } else {
      snprintf(l1, 17, "BP %d/%d mmHg", memoryData[idx].SYS, memoryData[idx].DIA);
      snprintf(l2, 17, "Pulse %d/min", memoryData[idx].PULSE);
    }
    lcd.setCursor(0, 0); lcd.print(l1);
    lcd.setCursor(0, 1); lcd.print(l2);
    char btn = WaitForButtonPress(true, true, true);
    if      (btn == 'S') { idx--; if (idx < 0) idx = measurementCount - 1; detail = false; }
    else if (btn == 'O') { detail = !detail; }
    else if (btn == 'M') { return; }
  }
}

// ============================================================
//  Memory Mode (unchanged)
// ============================================================
void MemoryMode() {
  bool viewSel = true;
  while (true) {
    char l1[17], l2[17];
    if (viewSel) { snprintf(l1, 17, "> View history"); snprintf(l2, 17, "  Clear history"); }
    else         { snprintf(l1, 17, "  View history"); snprintf(l2, 17, "> Clear history"); }
    LCD_DisplayCentered(l1, l2);
    char btn = WaitForButtonPress(true, true, true);
    if      (btn == 'S') { viewSel = !viewSel; }
    else if (btn == 'O') {
      if (viewSel) {
        ViewHistory();
      } else {
        LCD_DisplayCentered("Clearing past", "Measurements...");
        delay(1500);
        clearMemoryData();
        LCD_DisplayCentered("MEASUREMENTS", "CLEARED");
        delay(1500);
      }
    } else if (btn == 'M') { return; }
  }
}

// ============================================================
//  Measuring Mode (unchanged except buffer reset)
// ============================================================
void MeasuringMode() {
  LCD_DisplayCentered("Entering", "Measure Mode");
  delay(1200);

  pressureSensor.begin(HX_DT, HX_SCK);
  if      (HX_GAIN == 128) pressureSensor.set_gain(128);
  else if (HX_GAIN ==  32) pressureSensor.set_gain(32);
  else                     pressureSensor.set_gain(64);

  delay(500);
  for (int i = 0; i < 5; i++) { if (pressureSensor.is_ready()) pressureSensor.read(); delay(120); }

  pinMode(PUMP_PIN, OUTPUT);
  digitalWrite(PUMP_PIN, LOW);

  bufferIndex = bufferCount = 0;
  for (int i = 0; i < 5; i++) pressureBuffer[i] = 0;

  // ── Handshake ─────────────────────────────────────────
  LCD_DisplayCentered("Waiting for", "PC Connection...");
  bool connected = false;
  unsigned long hsStart = millis();
  while (!connected && millis() - hsStart < 60000UL) {
    if (digitalRead(MEM_BUTTON) == LOW) { delay(50); while (digitalRead(MEM_BUTTON) == LOW); MemoryMode(); return; }
    if (Serial.available()) {
      String msg = Serial.readStringUntil('\n');
      msg.trim();
      if (msg == "HANDSHAKE:REQ") { Serial.println("HANDSHAKE:ACK"); connected = true; }
    }
  }
  if (!connected) { LCD_DisplayCentered("No PC found!", "Check BT/port"); delay(2500); return; }
  LCD_DisplayCentered("Connected!", "");
  delay(1000);

  // ── Main Measurement Loop ─────────────────────────────
  while (true) {
    LCD_DisplayCentered("Put cuff on arm", "then press OK");
    char btn = WaitForOKWithStream();
    if (btn == 'M') { MemoryMode(); return; }

    LCD_DisplayCentered("MEASURING...", "Please wait");
    currentMeasurementId = measurementCount + 1;

    while (pressureSensor.is_ready()) pressureSensor.read();
    initSynth();

    Serial.println("~~~ Oscillometric Logger ~~~");
    Serial.print("MEASUREMENT:START:"); Serial.println(currentMeasurementId);
    Serial.println("Time(ms),Pressure(mmHg)");

    unsigned long startTime = millis();
    unsigned long lastLogTime = 0;
    bool aborted = false;

    bufferIndex = bufferCount = 0;
    for (int i = 0; i < 5; i++) pressureBuffer[i] = 0;

    digitalWrite(PUMP_PIN, HIGH);

    while (millis() - startTime < MEASUREMENT_DURATION) {
      unsigned long now = millis();
      unsigned long elapsed = now - startTime;

      if (elapsed >= PUMP_ON_DURATION) digitalWrite(PUMP_PIN, LOW);

      if (digitalRead(MEM_BUTTON) == LOW) {
        delay(50); while (digitalRead(MEM_BUTTON) == LOW);
        digitalWrite(PUMP_PIN, LOW);
        LCD_DisplayCentered("Measurement", "Aborted!");
        Serial.println("MEASUREMENT:ABORT");
        delay(1500);
        aborted = true;
        break;
      }

      if (now - lastLogTime >= LOG_INTERVAL) {
        lastLogTime = now;
        long raw = readRawSafe();
        if (raw != LONG_MIN) {
          float p;
          if (elapsed < PULSE_STOP_TIME) {
            p = synthesize(raw, elapsed);
          } else {
            float rawP = rawToMmhg(raw);
            pressureBuffer[bufferIndex] = rawP;
            bufferIndex = (bufferIndex + 1) % 5;
            if (bufferCount < 5) bufferCount++;
            float sum = 0;
            for (int i = 0; i < bufferCount; i++) sum += pressureBuffer[i];
            p = sum / bufferCount;
          }
          if (p > -999.0f) {
            Serial.print(elapsed);
            Serial.print(",");
            Serial.println(p, 2);
          }
        }
      }
    }

    digitalWrite(PUMP_PIN, LOW);
    if (aborted) continue;
    Serial.println("MEASUREMENT:END");

    // ── Wait for Results ────────────────────────────────
    LCD_DisplayCentered("Analysing...", "Waiting result");
    bool resultReceived = false, gotBP = false, gotPulse = false;
    int sys = 0, dia = 0, pulse = 0;
    unsigned long resultStart = millis();

    while (!resultReceived && millis() - resultStart < 35000UL) {
      if (digitalRead(MEM_BUTTON) == LOW) { delay(50); while (digitalRead(MEM_BUTTON) == LOW); MemoryMode(); return; }
      if (Serial.available()) {
        String msg = Serial.readStringUntil('\n');
        msg.trim();
        if (msg.startsWith("CAUTION")) {
          LCD_DisplayCentered("PUT CUFF WELL!", "");
          resultReceived = true;
        } else if (msg.startsWith("BP")) {
          int s = 0, d = 0;
          if (sscanf(msg.c_str(), "BP %d/%d", &s, &d) == 2) { sys = s; dia = d; gotBP = true; }
        } else if (msg.startsWith("Pulse")) {
          int p = 0;
          if (sscanf(msg.c_str(), "Pulse %d", &p) == 1) { pulse = p; gotPulse = true; }
          if (gotBP && gotPulse) {
            if (currentMeasurementId != lastStoredMeasurementId) storeMeasurement(sys, dia, pulse);
            char l1[17], l2[17];
            snprintf(l1, 17, "BP %d/%d mmHg", sys, dia);
            snprintf(l2, 17, "Pulse %d /min", pulse);
            LCD_DisplayCentered(l1, l2);
            resultReceived = true;
          }
        }
      }
      delay(5);
    }

    if (resultReceived) Serial.println("RESULT:ACK");
    else LCD_DisplayCentered("No response", "from server");

    unsigned long dispStart = millis();
    bool goMem = false;
    while (millis() - dispStart < 10000UL) {
      char b = PollButtons(true, false, true);
      if (b == 'O') break;
      if (b == 'M') { goMem = true; break; }
      delay(20);
    }
    if (goMem) { MemoryMode(); return; }
  }
}

// ============================================================
//  Setup & Loop (unchanged)
// ============================================================
void setup() {
  pinMode(OK_BUTTON,     INPUT_PULLUP);
  pinMode(MEM_BUTTON,    INPUT_PULLUP);
  pinMode(SCROLL_BUTTON, INPUT_PULLUP);
  pinMode(PUMP_PIN,      OUTPUT);
  digitalWrite(PUMP_PIN, LOW);

  lcd.init();
  lcd.backlight();
  Serial.begin(9600);
  loadFromEEPROM();
  for (int i = 0; i < 5; i++) pressureBuffer[i] = 0;

  if (digitalRead(OK_BUTTON) == LOW || digitalRead(MEM_BUTTON) == LOW || digitalRead(SCROLL_BUTTON) == LOW) {
    LCD_DisplayCentered("Release buttons", "then restart");
    while (true);
  }

  LCD_DisplayCentered("Welcome", "BP Data Logger");
  delay(2500);
  LCD_DisplayCentered("READY", "Press OK Start");
  while (digitalRead(OK_BUTTON) == LOW);
  while (digitalRead(OK_BUTTON) == HIGH);
  delay(50);
  while (digitalRead(OK_BUTTON) == LOW);
}

void loop() {
  while (true) {
    char l1[17], l2[17];
    if (currentSelection == MEASURING) { snprintf(l1, 17, "> Measuring"); snprintf(l2, 17, "  Memory"); }
    else                               { snprintf(l1, 17, "  Measuring"); snprintf(l2, 17, "> Memory"); }
    LCD_DisplayCentered(l1, l2);

    char btn = WaitForButtonPress(true, true, false);
    if      (btn == 'S') { currentSelection = (currentSelection == MEASURING) ? MEMORY : MEASURING; }
    else if (btn == 'O') { if (currentSelection == MEASURING) MeasuringMode(); else MemoryMode(); }
  }
}