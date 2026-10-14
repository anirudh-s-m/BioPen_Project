/*
 * Biopen (Quixotix Dual Fluid Mixing System) - bring-up & calibration sketch
 *
 * Flash as "Arduino Uno" through J1 with the USB-TTL adapter.
 * Serial Monitor: 115200 baud, line ending "Newline". Type 'help'.
 *
 * What it does:
 *   - Drives D9/D10 with Timer1 at 1 kHz, 16000-count resolution (same as firmware v2)
 *   - Identifies which analog pin each actuator's Purple feedback lands on ('id')
 *   - Measures raw ADC values at retracted / mid / extended for calibration ('cal')
 *   - Slow ramp moves of a known distance for measuring MM_PER_ML ('ra' / 'rb')
 *   - Encoder + button test ('enc'), OLED test (on boot)
 *
 * Firmware v2 parks fully retracted (0 %) and dispenses from READY = 8 mm commanded over
 * 8..81.3 mm; 'cal' calibrates that range. 'dz' shows the dead zone near the end stop.
 * All positions here are raw commanded mm (0..100).
 *
 * SAFETY: positions are limited to 0..81.3 mm unless you type 'unlock'. Run 'cal' and
 * 'dz' with the syringes removed so a full move can't crush anything.
 */
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

Adafruit_SSD1306 display(128, 32, &Wire, -1);
bool oledOk = false;

// ---- Pins (traced from Biopen.kicad_pcb) ----
const uint8_t PWM_A   = 9;    // OC1A -> ACT A header pin 3 -> Blue
const uint8_t PWM_B   = 10;   // OC1B -> ACT B header pin 3 -> Blue
const uint8_t FB_A    = A1;   // ACT A header pin 4 -> Purple (ATmega pin 24)  [expected]
const uint8_t FB_B    = A0;   // ACT B header pin 4 -> Purple (ATmega pin 23)  [expected]
const uint8_t ENC_CLK = 2;
const uint8_t ENC_DT  = 3;
const uint8_t ENC_BTN = 4;

const float    STROKE_MM   = 100.0;
const float    HOME_OFFSET_MM = 8.0;                     // READY, must match firmware v2
const float    TRAVEL_MM      = 73.3;                    // must match MAX_TRAVEL_MM in v2
const float    SAFE_MAX_MM    = HOME_OFFSET_MM + TRAVEL_MM;   // 81.3
const uint16_t PWM_TOP     = 15999;   // 16 MHz / 16000 = 1 kHz

bool  unlocked = false;
float cmdA = 0, cmdB = 0;

char    line[40];
uint8_t lineLen = 0;

// ------------------------------------------------------------------ PWM
void pwmInit() {
  pinMode(PWM_A, OUTPUT);
  pinMode(PWM_B, OUTPUT);
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  ICR1   = PWM_TOP;
  OCR1A  = 0;
  OCR1B  = 0;
  // Fast PWM, TOP = ICR1 (mode 14), non-inverting on OC1A/OC1B, no prescaler
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
}

uint16_t mmToCounts(float mm) {
  if (mm < 0) mm = 0;
  if (mm > STROKE_MM) mm = STROKE_MM;
  return (uint16_t)(mm / STROKE_MM * PWM_TOP + 0.5f);
}

float limitMm(float mm) {
  float hi = unlocked ? STROKE_MM : SAFE_MAX_MM;
  if (mm < 0) return 0;
  if (mm > hi) return hi;
  return mm;
}

void setPos(char ch, float mm) {
  mm = limitMm(mm);
  if (ch == 'a') { cmdA = mm; OCR1A = mmToCounts(mm); }
  else           { cmdB = mm; OCR1B = mmToCounts(mm); }
}

// ------------------------------------------------------------------ helpers
float readRaw(uint8_t pin) {
  analogRead(pin);                       // discard first sample after mux switch
  long s = 0;
  for (uint8_t i = 0; i < 16; i++) s += analogRead(pin);
  return s / 16.0;
}

void oled(const char* l1, const char* l2 = "") {
  if (!oledOk) return;
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);  display.println(l1);
  display.setCursor(0, 12); display.println(l2);
  display.display();
}

void flushInput() {
  delay(20);
  while (Serial.available()) Serial.read();
}

void printStatus() {
  Serial.print(F("A: cmd "));     Serial.print(cmdA, 2);
  Serial.print(F(" mm  A1 raw ")); Serial.print(readRaw(FB_A), 1);
  Serial.print(F("  |  B: cmd "));  Serial.print(cmdB, 2);
  Serial.print(F(" mm  A0 raw ")); Serial.println(readRaw(FB_B), 1);
}

// both feedback channels stable within 2 counts for 1 s
bool waitSettled(unsigned long timeoutMs) {
  float lastA = readRaw(FB_A), lastB = readRaw(FB_B);
  uint8_t stable = 0;
  unsigned long t0 = millis();
  while (millis() - t0 < timeoutMs) {
    delay(200);
    float a = readRaw(FB_A), b = readRaw(FB_B);
    if (fabs(a - lastA) <= 2 && fabs(b - lastB) <= 2) {
      if (++stable >= 5) return true;
    } else {
      stable = 0;
    }
    lastA = a;
    lastB = b;
  }
  return false;
}

// ------------------------------------------------------------------ commands
void help() {
  Serial.println(F("\nCommands:"));
  Serial.println(F("  r              read commanded positions + raw feedback (A1, A0)"));
  Serial.println(F("  w              watch readings at 5 Hz (any key stops)"));
  Serial.println(F("  a <mm>         jump actuator A to absolute commanded position (0..81.3)"));
  Serial.println(F("  b <mm>         jump actuator B to absolute position"));
  Serial.println(F("  ra <mm> <mm/s> slow ramp A by a relative distance (for MM_PER_ML test)"));
  Serial.println(F("  rb <mm> <mm/s> slow ramp B by a relative distance"));
  Serial.println(F("  id             move each actuator 15 mm and see which analog pin responds"));
  Serial.println(F("  dz             step both 0..15 mm, show where they actually start moving"));
  Serial.println(F("  cal            ready(8) / mid / full(81.3) both, print v2 calibration"));
  Serial.println(F("  trk <mm/s>     ramp both 20 mm at that speed, log command vs actual"));
  Serial.println(F("  enc            encoder + button test (any key stops)"));
  Serial.println(F("  unlock / lock  allow full 0..100 mm / back to 0..81.3 mm"));
}

void ramp(char ch, float delta, float speed) {
  if (speed <= 0 || speed > 6.0) speed = 2.0;
  float start  = (ch == 'a') ? cmdA : cmdB;
  float target = limitMm(start + delta);
  float dist   = target - start;
  unsigned long dur = (unsigned long)(fabs(dist) / speed * 1000.0);

  Serial.print(F("Ramping ")); Serial.print((char)toupper(ch));
  Serial.print(F(" from "));   Serial.print(start, 2);
  Serial.print(F(" to "));     Serial.print(target, 2);
  Serial.print(F(" mm over ")); Serial.print(dur / 1000.0, 1); Serial.println(F(" s"));
  oled("Ramping...");

  unsigned long t0 = millis();
  while (true) {
    unsigned long el = millis() - t0;
    float f = (dur == 0 || el >= dur) ? 1.0 : (float)el / dur;
    setPos(ch, start + dist * f);
    if (f >= 1.0) break;
    delay(20);
  }
  delay(500);
  Serial.print(F("Done. Commanded travel: ")); Serial.print(fabs(dist), 2); Serial.println(F(" mm"));
  Serial.println(F("If you dispensed water into a cup on a scale: MM_PER_ML = travel_mm / grams"));
  oled("Ramp done");
}

void identify() {
  for (uint8_t k = 0; k < 2; k++) {
    char  ch     = (k == 0) ? 'a' : 'b';
    float start  = (ch == 'a') ? cmdA : cmdB;
    float target = (start <= SAFE_MAX_MM - 15) ? start + 15 : start - 15;

    Serial.println(F("\nWaiting for both actuators to be still..."));
    waitSettled(20000);                    // boot retract may still be running
    float a0 = readRaw(A0), a1 = readRaw(A1);
    Serial.print(F("Moving actuator ")); Serial.print((char)toupper(ch)); Serial.println(F(" by 15 mm..."));
    setPos(ch, target);
    waitSettled(20000);
    float d0 = readRaw(A0) - a0;
    float d1 = readRaw(A1) - a1;
    Serial.print(F("  A0 changed by ")); Serial.print(d0, 1);
    Serial.print(F(",  A1 changed by ")); Serial.println(d1, 1);

    if (fabs(d0) < 20 && fabs(d1) < 20) {
      Serial.println(F("  -> no clear response. Did it physically move? Check Purple wiring / 12 V."));
    } else {
      Serial.print(F("  -> actuator ")); Serial.print((char)toupper(ch));
      Serial.print(F(" feedback is on "));
      Serial.println(fabs(d1) > fabs(d0) ? F("A1") : F("A0"));
      Serial.print(F("     (raw ")); Serial.print(((fabs(d1) > fabs(d0)) ? d1 : d0) > 0 ? F("rises") : F("falls"));
      Serial.println(F(" when extending)"));
    }
    setPos(ch, start);
    waitSettled(20000);
  }
  Serial.println(F("\nExpected from the PCB trace: A -> A1, B -> A0."));
}

void reportCal(const __FlashStringHelper* name, float rHome, float rMid, float rFull) {
  float slope    = (rFull - rHome) / TRAVEL_MM;                       // counts per mm
  float midErrMm = (rMid - (rHome + slope * TRAVEL_MM / 2)) / slope;
  Serial.print(F("  ")); Serial.print(name);
  Serial.print(F(": home ")); Serial.print(rHome, 1);
  Serial.print(F(", mid "));  Serial.print(rMid, 1);
  Serial.print(F(", full ")); Serial.print(rFull, 1);
  Serial.print(F("  -> ")); Serial.print(slope, 2); Serial.print(F(" counts/mm, mid linearity error "));
  Serial.print(midErrMm, 2); Serial.println(F(" mm"));
}

// Calibrates the range firmware v2 actually uses: home (HOME_OFFSET_MM) to home + TRAVEL_MM.
// All three points are approached moving forward, the same direction as a dispense.
void calibrate() {
  Serial.println(F("\nCalibration: make sure nothing can be crushed. Retracting both..."));
  oled("Calibrating", "retracting");
  setPos('a', 0); setPos('b', 0);
  if (!waitSettled(25000)) Serial.println(F("  warning: feedback did not settle (wiring? still moving?)"));

  Serial.println(F("READY position (8 mm)..."));
  oled("Calibrating", "home");
  setPos('a', HOME_OFFSET_MM); setPos('b', HOME_OFFSET_MM);
  if (!waitSettled(25000)) Serial.println(F("  warning: did not settle"));
  float rAh = readRaw(FB_A), rBh = readRaw(FB_B);

  Serial.println(F("Mid position..."));
  oled("Calibrating", "mid");
  setPos('a', HOME_OFFSET_MM + TRAVEL_MM / 2); setPos('b', HOME_OFFSET_MM + TRAVEL_MM / 2);
  if (!waitSettled(25000)) Serial.println(F("  warning: did not settle"));
  float rAm = readRaw(FB_A), rBm = readRaw(FB_B);

  Serial.println(F("Full position (81.3 mm)..."));
  oled("Calibrating", "full");
  setPos('a', HOME_OFFSET_MM + TRAVEL_MM); setPos('b', HOME_OFFSET_MM + TRAVEL_MM);
  if (!waitSettled(25000)) Serial.println(F("  warning: did not settle"));
  float rAf = readRaw(FB_A), rBf = readRaw(FB_B);

  Serial.println(F("\nResults:"));
  reportCal(F("A (A1)"), rAh, rAm, rAf);
  reportCal(F("B (A0)"), rBh, rBm, rBf);

  Serial.println(F("\nPaste into Biopen_firmware_v2.ino:"));
  Serial.print(F("const float FB_A_RAW_HOME = ")); Serial.print(rAh, 1); Serial.println(';');
  Serial.print(F("const float FB_A_RAW_FULL = ")); Serial.print(rAf, 1); Serial.println(';');
  Serial.print(F("const float FB_B_RAW_HOME = ")); Serial.print(rBh, 1); Serial.println(';');
  Serial.print(F("const float FB_B_RAW_FULL = ")); Serial.print(rBf, 1); Serial.println(';');

  Serial.println(F("\nReturning to home..."));
  setPos('a', HOME_OFFSET_MM); setPos('b', HOME_OFFSET_MM);
  oled("Calibration done");
}

// Steps both actuators up from fully retracted in 1 mm commands and reports how far each
// actually moved (nominal 6.75 counts/mm), to show where the dead zone ends.
void deadZone() {
  Serial.println(F("\nDead-zone test: retracting both..."));
  oled("Dead zone test");
  setPos('a', 0); setPos('b', 0);
  waitSettled(25000);
  float a0 = readRaw(FB_A), b0 = readRaw(FB_B);
  Serial.println(F("cmd mm | A moved mm | B moved mm"));
  for (uint8_t c = 1; c <= 15; c++) {
    setPos('a', c); setPos('b', c);
    waitSettled(6000);
    float da = fabs(readRaw(FB_A) - a0) / 6.75;
    float db = fabs(readRaw(FB_B) - b0) / 6.75;
    Serial.print(F("  ")); Serial.print(c);
    Serial.print(F("    |   ")); Serial.print(da, 2);
    Serial.print(F("     |   ")); Serial.println(db, 2);
  }
  Serial.println(F("Each actuator's dead zone ends where 'moved' starts rising."));
  setPos('a', HOME_OFFSET_MM); setPos('b', HOME_OFFSET_MM);
  oled("Dead zone done");
}

// Ramps both actuators 20 mm forward from home at `speed` mm/s and logs commanded vs
// actual (from feedback, ~6.7 counts/mm) every 100 ms, then holds 2 s and returns home.
// Shows whether the actuator follows smoothly or pauses and catches up.
void track(float speed) {
  if (speed <= 0 || speed > 6.0) speed = 1.0;
  const float dist = 20.0, CPM = 6.7;
  setPos('a', HOME_OFFSET_MM); setPos('b', HOME_OFFSET_MM);
  Serial.println(F("\nTrack test: going to home and waiting..."));
  oled("Track test");
  waitSettled(20000);
  float a0 = readRaw(FB_A), b0 = readRaw(FB_B);
  unsigned long dur = (unsigned long)(dist / speed * 1000.0);
  Serial.print(F("Ramping 20 mm at ")); Serial.print(speed, 2); Serial.println(F(" mm/s"));
  Serial.println(F("t s | cmd mm | A actual (lag) | B actual (lag)"));
  unsigned long t0 = millis(), lastLog = 0;
  while (true) {
    unsigned long el = millis() - t0;
    float f = (el >= dur) ? 1.0 : (float)el / dur;
    float c = dist * f;
    setPos('a', HOME_OFFSET_MM + c); setPos('b', HOME_OFFSET_MM + c);
    if (el - lastLog >= 100 || el >= dur + 2000) {
      lastLog = el;
      float ma = (a0 - readRaw(FB_A)) / CPM, mb = (b0 - readRaw(FB_B)) / CPM;
      Serial.print(el / 1000.0, 1); Serial.print(F(" | ")); Serial.print(c, 2);
      Serial.print(F(" | ")); Serial.print(ma, 2); Serial.print(F(" (")); Serial.print(c - ma, 2);
      Serial.print(F(") | ")); Serial.print(mb, 2); Serial.print(F(" (")); Serial.print(c - mb, 2);
      Serial.println(')');
    }
    if (el >= dur + 2000) break;      // keep logging 2 s after the ramp ends
    delay(20);
  }
  Serial.println(F("Returning home..."));
  setPos('a', HOME_OFFSET_MM); setPos('b', HOME_OFFSET_MM);
  oled("Track done");
}

void encoderTest() {
  Serial.println(F("Turn the knob / press the button. Send any key to stop."));
  oled("Encoder test");
  flushInput();
  int  lastClk = digitalRead(ENC_CLK);
  bool lastBtn = digitalRead(ENC_BTN);
  long count = 0;
  while (!Serial.available()) {
    int clk = digitalRead(ENC_CLK);
    if (clk != lastClk && clk == LOW) {
      count += (digitalRead(ENC_DT) != clk) ? 1 : -1;
      Serial.print(F("count ")); Serial.println(count);
    }
    lastClk = clk;
    bool b = digitalRead(ENC_BTN);
    if (b != lastBtn) {
      Serial.println(b == LOW ? F("button pressed") : F("button released"));
      delay(20);
    }
    lastBtn = b;
  }
  flushInput();
}

void watch() {
  Serial.println(F("Watching (any key stops)..."));
  flushInput();
  while (!Serial.available()) {
    printStatus();
    delay(200);
  }
  flushInput();
}

void handle(char* s) {
  char* cmd = strtok(s, " ");
  if (!cmd) return;
  char* a1 = strtok(NULL, " ");
  char* a2 = strtok(NULL, " ");

  if      (!strcmp(cmd, "help")) help();
  else if (!strcmp(cmd, "r"))    printStatus();
  else if (!strcmp(cmd, "w"))    watch();
  else if ((!strcmp(cmd, "a") || !strcmp(cmd, "b")) && a1) { setPos(cmd[0], atof(a1)); delay(50); printStatus(); }
  else if ((!strcmp(cmd, "ra") || !strcmp(cmd, "rb")) && a1) ramp(cmd[1], atof(a1), a2 ? atof(a2) : 2.0);
  else if (!strcmp(cmd, "id"))   identify();
  else if (!strcmp(cmd, "cal"))  calibrate();
  else if (!strcmp(cmd, "dz"))   deadZone();
  else if (!strcmp(cmd, "trk"))  track(a1 ? atof(a1) : 1.0);
  else if (!strcmp(cmd, "enc"))  encoderTest();
  else if (!strcmp(cmd, "unlock")) { unlocked = true;  Serial.println(F("Range now 0..100 mm. Careful.")); }
  else if (!strcmp(cmd, "lock"))   { unlocked = false; Serial.println(F("Range now 0..81.3 mm."));
                                     setPos('a', cmdA); setPos('b', cmdB); }
  else { Serial.print(F("Unknown: ")); Serial.println(cmd); }
}

// ------------------------------------------------------------------ main
void setup() {
  pwmInit();
  // Start at a non-zero duty straight away. The L12-I picks its input mode once, at its own
  // power-up: a flat 0 V on the Blue lead looks like the 0-5 V ANALOG mode, a pulse train
  // looks like PWM mode. Power-cycle the 12 V AFTER this sketch is running.
  setPos('a', 2.0);                        // 2 % pulse train, NOT 0 % (flat 0 V)
  setPos('b', 2.0);
  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT,  INPUT_PULLUP);
  pinMode(ENC_BTN, INPUT_PULLUP);

  Serial.begin(115200);
  Wire.begin();
  oledOk = display.begin(SSD1306_SWITCHCAPVCC, 0x3C);
  oled("Biopen bring-up", "Serial 115200");

  Serial.println(F("\n=== Biopen bring-up ==="));
  Serial.println(F("If this text is readable, the 16 MHz crystal and 'Arduino Uno' board setting agree."));
  Serial.println(oledOk ? F("OLED found at 0x3C.") : F("OLED NOT found at 0x3C - check header / address."));
  Serial.println(F("Actuators commanded to 2 mm (2 % duty). PWM: 1 kHz, 16000 counts."));
  Serial.println(F("If the 12 V was already on before this sketch started, unplug and replug it now."));
  help();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        line[lineLen] = 0;
        Serial.print(F("> ")); Serial.println(line);
        handle(line);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(line) - 1) {
      line[lineLen++] = tolower(c);
    }
  }
}
