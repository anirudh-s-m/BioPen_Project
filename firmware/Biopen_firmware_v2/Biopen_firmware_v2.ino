/*
 * Biopen (Quixotix Dual Fluid Mixing System) - firmware v2
 * Target: ATmega328P @ 16 MHz on the Biopen PCB. Flash as "Arduino Uno" through J1.
 *
 * Changes from v1:
 *  1. Time-based synchronized ramp. Both actuators follow ONE shared elapsed-time
 *     fraction, so the ratio holds throughout the move (not just at the end) and
 *     neither actuator idles while waiting for an integer step.
 *  2. Flow rate (mL/s) is a menu setting. Move duration = volume / flow rate, so total
 *     flow no longer depends on the ratio. Clamped so neither actuator exceeds
 *     MAX_SPEED_MMPS.
 *  3. Timer1 drives D9/D10 at 1 kHz with 16000 counts (was ~490 Hz, 255 counts).
 *     Position resolution goes from 0.39 mm to ~0.006 mm per count.
 *  4. Real 100 mm stroke scaling. Volume calibration is kept EQUIVALENT to v1 (same mm
 *     per displayed mL, same max travel) until it is re-measured.
 *  5. The set ratio is honoured: limits are applied in the menu instead of silently
 *     moving volume to the other syringe.
 *  6. Optional feedback-based jam detection (off until calibrated with the bring-up sketch).
 *  7. Long-press the button on the volume screen to home both actuators for refill.
 *     The OLED is refreshed every 500 ms during moves, not every tick.
 *  8. Encoder read on hardware interrupts (D2/D3) with a quadrature state machine, so no
 *     clicks are lost during OLED redraws; volume and flow accelerate 5x when spun fast.
 *  9. Boot homing runs in the background: menus appear at once, and only a dispense
 *     started within ~13 s of power-up waits (with a countdown).
 * 10. PARK = fully retracted end of the pen (0 % duty): reset, power-up and "home" all go
 *     there, as in v1. The L12-I ignores commands below ~5.5 mm and then jumps ~3.8 mm
 *     ('dz', 2026-10-03), so dispensing starts from READY = 8 mm commanded (position 0 in
 *     this file). The first dispense after a park moves PARK -> READY first (primes).
 * 12. At power-up a 2 % pulse train is sent for the first 2.5 s before going to 0 %, so the
 *     actuators lock into PWM mode (a flat 0 V at their power-up selects ANALOG mode).
 * 11. Test console on the Serial Monitor (run / home / gains, see TEST CONSOLE) and a
 *     SCORE line after every move for tuning the lead correction.
 *
 * Do not use analogWrite() on D9/D10 anywhere - it would reconfigure Timer1.
 */
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

Adafruit_SSD1306 display(128, 32, &Wire, -1);

// ---------------- PINS (traced from Biopen.kicad_pcb) ----------------
const uint8_t PWM_A   = 9;    // OC1A -> ACT A header pin 3 -> Blue
const uint8_t PWM_B   = 10;   // OC1B -> ACT B header pin 3 -> Blue
const uint8_t FB_A    = A1;   // ACT A header pin 4 -> Purple (ATmega pin 24)
const uint8_t FB_B    = A0;   // ACT B header pin 4 -> Purple (ATmega pin 23)
const uint8_t ENC_CLK = 2;
const uint8_t ENC_DT  = 3;
const uint8_t ENC_BTN = 4;

// ---------------- ACTUATOR (Actuonix L12-100-210-12-I) ----------------
const float    STROKE_MM         = 100.0;  // PWM duty % = stroke %
const uint16_t PWM_TOP           = 15999;  // 16 MHz / 16000 = 1 kHz
const float    MAX_SPEED_MMPS    = 5.5;    // datasheet 6.5 no-load; ~1 mm/s kept spare so the
                                           // lead correction can still catch up after a pause
const float    HOMING_SPEED_MMPS = 4.0;
const float    BOOT_SPEED_MMPS   = 6.0;    // used only to estimate the power-up homing time
// READY (position 0) = HOME_OFFSET_MM commanded, inside the actuator's smooth region.
// PARK = 0 % duty = position -HOME_OFFSET_MM. Must match Biopen_bringup.
const float    HOME_OFFSET_MM    = 8.0;
const float    HOME_APPROACH_MM  = HOME_OFFSET_MM;   // moves may go down to PARK
// Pulse train sent at power-up before dropping to 0 %: the L12-I picks its input mode when
// it powers up, and a flat 0 V on the Blue lead would select the 0-5 V analog mode.
const float         BOOT_PWM_MM  = 2.0;    // 2 % duty
const unsigned long BOOT_PWM_MS  = 2500;

// ---------------- VOLUME CALIBRATION ----------------
// Legacy-equivalent defaults. v1 used a virtual 180 mm stroke (real 100 mm) and showed
// volume as internal/5, so one displayed mL was 1.9 * (100/180) * 5 = 5.278 real mm,
// and the furthest v1 ever went was 132/180 of stroke = 73.3 mm. Keeping those numbers
// means v2 dispenses the same physical amount per displayed mL as v1 did.
// Re-measure with the bring-up sketch ('ra'/'rb' + scale) and replace.
const float MAX_TRAVEL_MM = 73.3;
const float MM_PER_ML     = 5.278;

// ---------------- FEEDBACK (set from bring-up 'cal' output) ----------------
// Raw analogRead at home (position 0) and at full travel (position MAX_TRAVEL_MM).
// Raw FALLS as the actuator extends; readMm() handles either direction.
// ESTIMATES for READY (8 mm) and READY + 73.3 (81.3 mm), worked out from the 2026-10-03
// PWM-mode 'cal' (10 mm -> 612.6 / 614.1, 83.3 mm -> 123.0 / 119.1, 6.68 / 6.75 counts/mm).
// Replace with a new 'cal' from Biopen_bringup (HOME_OFFSET_MM = 8 there too).
const bool  ENABLE_FEEDBACK_MONITORING = true;
const float FB_A_RAW_HOME = 626.0;   // (A1)
const float FB_A_RAW_FULL = 136.4;
const float FB_B_RAW_HOME = 627.6;   // (A0)
const float FB_B_RAW_FULL = 132.6;
// The L12-I sometimes pauses ~1-2 s and lags ~3 mm before catching up, so allow for that.
const float         STALL_TOL_MM   = 5.0;   // allowed lag between command and actual
const unsigned long STALL_TIME_MS  = 1500;  // lag must persist this long to count as a jam
const unsigned long STALL_CHECK_MS = 250;
const float         SETTLE_TOL_MM  = 2.0;   // measured linearity error up to ~1.4 mm
// (The 100 ms position log used during tuning was removed to free flash; the per-move
//  SCORE line below still reports tracking quality.)
bool                FEEDBACK_DEBUG = false;  // prints the "settled" line after each move (serial: log on/off)
// Feedback is read as the average of ADC_SAMPLES conversions (~0.11 ms each). 36 samples
// span ~4 ms = 4 periods of our 1 kHz PWM, so PWM/motor ripple averages out instead of
// aliasing into 1-3 mm fake jumps (seen while both motors run).
const uint8_t       ADC_SAMPLES    = 36;

// Lead correction (needs feedback). The L12-I's internal controller waits until it is
// 1-3 mm behind before it moves again, so slow moves go stop-start and stop ~1.5 mm short.
// While moving, the command sent to the actuator is pushed AHEAD of the target by
// KP_LEAD_A/B x (how far it is behind), capped at LEAD_MAX_MM, and only in the direction of
// travel (never pulls a plunger back). At the end it keeps nudging until within FINAL_TOL_MM.
bool                ENABLE_LEAD_CORRECTION = true;   // serial: lead on/off
// Tuned 2026-10-03 with the console (SCORE lines, 0.26-2.4 mm/s, no load). Lead off:
// rms 1.2-2.2 mm, stalls up to 4 mm. With these: rms ~0.2-0.6 mm, worst lag ~0.3-1.3 mm.
// kB 3.0 overshot ~0.5 mm; between 1.5 and 3.0 run-to-run scatter (~0.3-0.5 mm) is larger
// than the effect of the gain, so these sit mid-range. Change live with ka / kb.
// These three can be changed live from the Serial Monitor (see TEST CONSOLE below).
float               KP_LEAD_A        = 2.0;
float               KP_LEAD_B        = 2.5;
float               LEAD_MAX_MM      = 3.0;
const float         FINAL_TOL_MM     = 0.4;
const unsigned long FINAL_TIMEOUT_MS = 2500;

// ---------------- UI ----------------
const int VOL_STEP_10   = 2;     // volume in tenths of mL: 0.2 mL steps
const int VOL_MIN_10    = 2;
const int VOL_MAX_10    = 300;   // 30.0 mL (same ceiling as v1)
const int FLOW_STEP_100 = 5;     // flow in hundredths of mL/s: 0.05 steps
const int FLOW_MIN_100  = 5;
const int FLOW_MAX_100  = 300;   // 3.00 mL/s menu ceiling; the REAL limit is per ratio:
                                 // MAX_SPEED_MMPS / (MM_PER_ML x larger share), see maxFlow100()
const int RATIO_STEP    = 5;

const unsigned long TICK_MS        = 20;
const unsigned long UI_REFRESH_MS  = 500;
const unsigned long SETTLE_MS      = 400;  // used when feedback is off
const unsigned long LONG_PRESS_MS  = 1500;

// ---------------- STATE ----------------
enum State { WELCOME, SET_VOLUME, SET_BASE, SET_RATIO, SET_FLOW_RATE, RUN_CYCLE, HOMING };
State state = WELCOME;

// Declared up here (not next to readButton) because the Arduino IDE auto-inserts function
// prototypes before the first function, and those prototypes need this type to exist.
enum Btn { BTN_NONE, BTN_SHORT, BTN_LONG };

int  vol10        = 10;    // 1.0 mL
char baseMaterial = 'A';
int  basePercent  = 50;
int  flow100      = 25;    // 0.25 mL/s

float posA = 0;            // commanded absolute plunger positions, mm
float posB = 0;

// ================================================================ PWM (Timer1)
void pwmInit() {
  pinMode(PWM_A, OUTPUT);
  pinMode(PWM_B, OUTPUT);
  TCCR1A = 0;
  TCCR1B = 0;
  TCNT1  = 0;
  ICR1   = PWM_TOP;
  OCR1A  = 0;
  OCR1B  = 0;
  // Fast PWM with TOP = ICR1 (mode 14), non-inverting on OC1A/OC1B, no prescaler
  TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
}

uint16_t mmToCounts(float mm) {
  if (mm < 0) mm = 0;
  if (mm > STROKE_MM) mm = STROKE_MM;
  return (uint16_t)(mm / STROKE_MM * PWM_TOP + 0.5f);
}

// mm are measured from home; the home offset is added only here.
void writeA(float mm) { OCR1A = mmToCounts(mm + HOME_OFFSET_MM); }
void writeB(float mm) { OCR1B = mmToCounts(mm + HOME_OFFSET_MM); }

// ================================================================ INPUT
// Encoder on hardware interrupts (D2 = INT0, D3 = INT1), so no click is lost while the
// OLED is redrawing. A quadrature state machine tracks every edge: contact bounce just
// steps forward and back and cancels out. One count per full cycle, landing on the rest
// state (both pins HIGH) - the same direction and step size as the v1 polling code.
volatile int8_t  encQuarter = 0;   // net quarter-steps since the last rest state
volatile int     encSteps   = 0;   // whole steps not yet consumed by the menu
volatile uint8_t encPrev    = 3;

// index = (previous state << 2) | new state, state = (CLK << 1) | DT
const int8_t QTAB[16] = { 0, -1,  1,  0,
                          1,  0,  0, -1,
                         -1,  0,  0,  1,
                          0,  1, -1,  0 };

void encoderISR() {
  uint8_t pins = PIND;                                   // D2 = PD2, D3 = PD3
  uint8_t s = (((pins >> 2) & 1) << 1) | ((pins >> 3) & 1);
  encQuarter += QTAB[(encPrev << 2) | s];
  encPrev = s;
  if (s == 3) {                                          // at rest
    if (encQuarter >= 2)       encSteps++;
    else if (encQuarter <= -2) encSteps--;
    encQuarter = 0;
  }
}

// Steps since the last call (0 if none). Fast spinning (< ENC_FAST_MS between reads that
// return steps) is multiplied by `accel`, so long ranges can be crossed quickly.
const unsigned long ENC_FAST_MS = 60;
unsigned long lastEncMs = 0;

int encoderTake(int accel) {
  noInterrupts();
  int d = encSteps;
  encSteps = 0;
  interrupts();
  if (d == 0) return 0;
  unsigned long now = millis();
  if (accel > 1 && now - lastEncMs < ENC_FAST_MS) d *= accel;
  lastEncMs = now;
  return d;
}

// Waits for release, so a held button never triggers twice.
Btn readButton() {
  if (digitalRead(ENC_BTN) == HIGH) return BTN_NONE;
  delay(30);
  if (digitalRead(ENC_BTN) == HIGH) return BTN_NONE;
  unsigned long t0 = millis();
  while (digitalRead(ENC_BTN) == LOW) { }
  unsigned long held = millis() - t0;
  delay(30);
  return (held >= LONG_PRESS_MS) ? BTN_LONG : BTN_SHORT;
}

void waitForPress() {
  while (readButton() == BTN_NONE) { }
}

// ================================================================ DISPLAY
void showMessage(const char* line1, const char* line2 = "", const char* line3 = "") {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(20, 0);  display.println(line1);
  display.setCursor(20, 10); display.println(line2);
  display.setCursor(20, 20); display.println(line3);
  display.display();
}

void showNumber(const char* title, float value, uint8_t decimals, const char* unit,
                const char* hint = "") {
  char num[12];
  char buf[22];
  dtostrf(value, 1, decimals, num);
  strcpy(buf, num); strcat(buf, " "); strcat(buf, unit);
  showMessage(title, buf, hint);
}

// "A: 70%" without snprintf (printf support alone costs ~1.5 KB of flash).
void fmtShare(char* buf, char who, int pct) {
  buf[0] = who; buf[1] = ':'; buf[2] = ' ';
  itoa(pct, buf + 3, 10);
  strcat(buf, "%");
}

// ================================================================ HELPERS
float remainingMl(float pos) {
  if (pos < 0) pos = 0;                    // parked counts as full
  float r = (MAX_TRAVEL_MM - pos) / MM_PER_ML;
  return (r > 0) ? r : 0;
}

int maxVol10() {
  float total = remainingMl(posA) + remainingMl(posB);
  int m = (int)(total * 10.0 + 0.001);
  m -= m % VOL_STEP_10;
  return (m > VOL_MAX_10) ? VOL_MAX_10 : m;
}

// Allowed base % so that BOTH shares fit in what is left of each syringe.
void ratioLimits(int &pMin, int &pMax) {
  float v        = vol10 / 10.0;
  float remBase  = remainingMl(baseMaterial == 'A' ? posA : posB);
  float remOther = remainingMl(baseMaterial == 'A' ? posB : posA);
  float hi = 100.0 * remBase / v;
  float lo = 100.0 - 100.0 * remOther / v;
  if (hi > 100) hi = 100;
  if (lo < 0)   lo = 0;
  pMax = (int)floor(hi + 0.001);
  pMin = (int)ceil(lo - 0.001);
  if (pMin > pMax) pMin = pMax;
}

void shareFractions(float &rA, float &rB) {
  rA = basePercent / 100.0;
  if (baseMaterial == 'B') rA = 1.0 - rA;
  rB = 1.0 - rA;
}

// Highest flow (hundredths of mL/s) that keeps the larger share under MAX_SPEED_MMPS.
int maxFlow100() {
  float rA, rB;
  shareFractions(rA, rB);
  float rMax = (rA > rB) ? rA : rB;
  int m = (int)floor(MAX_SPEED_MMPS / (MM_PER_ML * rMax) * 100.0);
  m -= m % FLOW_STEP_100;
  if (m > FLOW_MAX_100) m = FLOW_MAX_100;
  if (m < FLOW_MIN_100) m = FLOW_MIN_100;
  return m;
}

// ================================================================ FEEDBACK
// Actual position in mm from home.
float readMm(uint8_t pin, float rawHome, float rawFull) {
  analogRead(pin);
  long s = 0;
  for (uint8_t i = 0; i < ADC_SAMPLES; i++) s += analogRead(pin);
  float raw = (float)s / ADC_SAMPLES;
  return (raw - rawHome) / (rawFull - rawHome) * MAX_TRAVEL_MM;
}
float measuredA() { return readMm(FB_A, FB_A_RAW_HOME, FB_A_RAW_FULL); }
float measuredB() { return readMm(FB_B, FB_B_RAW_HOME, FB_B_RAW_FULL); }

// Median of the last 3 readings (one per 20 ms tick). Rejects the single-sample spikes
// seen while the motors run (apparent 0.5-1.5 mm backward jumps), ~20 ms extra delay.
float histA[3], histB[3];
uint8_t histI = 0;

float med3(float a, float b, float c) { return max(min(a, b), min(max(a, b), c)); }

void fbReset() {
  float a = measuredA(), b = measuredB();
  for (uint8_t i = 0; i < 3; i++) { histA[i] = a; histB[i] = b; }
  histI = 0;
}

void fbSample(float &fA, float &fB) {
  histA[histI] = measuredA();
  histB[histI] = measuredB();
  histI = (histI + 1) % 3;
  fA = med3(histA[0], histA[1], histA[2]);
  fB = med3(histB[0], histB[1], histB[2]);
}

bool          lagA = false, lagB = false;
unsigned long lagSinceA = 0, lagSinceB = 0;

void resetStall() { lagA = lagB = false; }

// Stop both actuators where they actually are, report, wait for the user.
void handleJam(char which, float mA, float mB, const __FlashStringHelper* where) {
  Serial.print(F("JAM ")); Serial.print(where);
  Serial.print(F("  A cmd ")); Serial.print(posA, 2); Serial.print(F(" meas ")); Serial.print(mA, 2);
  Serial.print(F("  |  B cmd ")); Serial.print(posB, 2); Serial.print(F(" meas ")); Serial.println(mB, 2);
  posA = constrain(mA, 0, MAX_TRAVEL_MM);
  posB = constrain(mB, 0, MAX_TRAVEL_MM);
  writeA(posA);
  writeB(posB);
  Serial.print(F("JAM detected on actuator ")); Serial.println(which);
  showMessage(which == 'A' ? "JAM: actuator A" : "JAM: actuator B", "check syringe", "press to continue");
  waitForPress();
}

// Returns false (after handling) if an actuator has lagged too far for too long.
bool stallCheck(float mA, float mB) {
  unsigned long now = millis();

  if (fabs(posA - mA) > STALL_TOL_MM) {
    if (!lagA) { lagA = true; lagSinceA = now; }
    else if (now - lagSinceA > STALL_TIME_MS) { handleJam('A', mA, mB, F("during move")); return false; }
  } else lagA = false;

  if (fabs(posB - mB) > STALL_TOL_MM) {
    if (!lagB) { lagB = true; lagSinceB = now; }
    else if (now - lagSinceB > STALL_TIME_MS) { handleJam('B', mA, mB, F("during move")); return false; }
  } else lagB = false;

  return true;
}

bool settle() {
  if (!ENABLE_FEEDBACK_MONITORING) {
    delay(SETTLE_MS);
    return true;
  }
  unsigned long t0 = millis();
  while (millis() - t0 < 3000) {
    float mA = measuredA(), mB = measuredB();
    if (fabs(posA - mA) < SETTLE_TOL_MM && fabs(posB - mB) < SETTLE_TOL_MM) {
      if (FEEDBACK_DEBUG) {
        Serial.print(F("settled after ")); Serial.print(millis() - t0); Serial.print(F(" ms"));
        Serial.print(F("  A err ")); Serial.print(posA - mA, 2);
        Serial.print(F("  B err ")); Serial.println(posB - mB, 2);
      }
      return true;
    }
    delay(50);
  }
  float mA = measuredA(), mB = measuredB();
  if (fabs(posA - mA) > STALL_TOL_MM) { handleJam('A', mA, mB, F("after move (settle)")); return false; }
  if (fabs(posB - mB) > STALL_TOL_MM) { handleJam('B', mA, mB, F("after move (settle)")); return false; }
  return true;   // close enough (between settle and stall tolerance)
}

// ================================================================ MOTION
// Extra command in the direction of travel, proportional to how far behind the actuator is.
float leadFor(int8_t dir, float lagMm, float kp) {
  if (dir == 0) return 0;
  float l = kp * lagMm;
  if (dir > 0) return constrain(l, 0, LEAD_MAX_MM);
  return constrain(l, -LEAD_MAX_MM, 0);
}

bool useLead() { return ENABLE_LEAD_CORRECTION && ENABLE_FEEDBACK_MONITORING; }

// Move both actuators from where they are to (tA, tB) over durMs, on one shared
// time fraction. Each tick computes the target directly from elapsed time, so a slow
// display update or tick jitter never changes the trajectory.
bool moveBoth(float tA, float tB, unsigned long durMs, const char* label) {
  tA = constrain(tA, -HOME_APPROACH_MM, MAX_TRAVEL_MM);
  tB = constrain(tB, -HOME_APPROACH_MM, MAX_TRAVEL_MM);
  const float sA = posA, sB = posB;
  const float dA = tA - sA, dB = tB - sB;
  const int8_t dirA = (dA > 0.01) ? 1 : (dA < -0.01 ? -1 : 0);
  const int8_t dirB = (dB > 0.01) ? 1 : (dB < -0.01 ? -1 : 0);
  if (durMs < TICK_MS) durMs = TICK_MS;

  showMessage(label, "0%");
  resetStall();
  float fA = 0, fB = 0;                      // filtered measured positions
  if (ENABLE_FEEDBACK_MONITORING) fbReset();
  unsigned long t0 = millis(), lastUi = t0, lastStall = t0;
  // Tracking score for this move (during the ramp only): RMS error, worst lag, worst lead.
  float sumA2 = 0, sumB2 = 0, maxLagA = 0, maxLagB = 0, maxAheadA = 0, maxAheadB = 0;
  unsigned int nStat = 0;

  while (true) {
    unsigned long el = millis() - t0;
    float f = (el >= durMs) ? 1.0 : (float)el / (float)durMs;
    posA = sA + dA * f;
    posB = sB + dB * f;
    if (ENABLE_FEEDBACK_MONITORING) {
      fbSample(fA, fB);
      if (el > 300) {                          // skip the first 0.3 s (start-up transient)
        float eA = (posA - fA) * (dirA >= 0 ? 1 : -1);   // + = behind, - = ahead
        float eB = (posB - fB) * (dirB >= 0 ? 1 : -1);
        sumA2 += eA * eA; sumB2 += eB * eB; nStat++;
        if (eA > maxLagA) maxLagA = eA;
        if (eB > maxLagB) maxLagB = eB;
        if (-eA > maxAheadA) maxAheadA = -eA;
        if (-eB > maxAheadB) maxAheadB = -eB;
      }
    }
    if (useLead()) {
      writeA(posA + leadFor(dirA, posA - fA, KP_LEAD_A));
      writeB(posB + leadFor(dirB, posB - fB, KP_LEAD_B));
    } else {
      writeA(posA);
      writeB(posB);
    }
    if (f >= 1.0) break;

    unsigned long now = millis();
    if (ENABLE_FEEDBACK_MONITORING && now - lastStall >= STALL_CHECK_MS) {
      lastStall = now;
      if (!stallCheck(fA, fB)) return false;
    }
    if (now - lastUi >= UI_REFRESH_MS) {
      lastUi = now;
      char pct[8];
      itoa((int)(f * 100), pct, 10); strcat(pct, "%");
      showMessage(label, pct);
    }
    delay(TICK_MS);
  }

  if (ENABLE_FEEDBACK_MONITORING && nStat > 0) {
    Serial.print(F("SCORE  A rms ")); Serial.print(sqrt(sumA2 / nStat), 2);
    Serial.print(F(" lag ")); Serial.print(maxLagA, 2);
    Serial.print(F(" ahead ")); Serial.print(maxAheadA, 2);
    Serial.print(F("  |  B rms ")); Serial.print(sqrt(sumB2 / nStat), 2);
    Serial.print(F(" lag ")); Serial.print(maxLagB, 2);
    Serial.print(F(" ahead ")); Serial.print(maxAheadB, 2);
    Serial.print(F("  (kA ")); Serial.print(KP_LEAD_A, 2);
    Serial.print(F(" kB ")); Serial.print(KP_LEAD_B, 2);
    Serial.print(F(" max ")); Serial.print(LEAD_MAX_MM, 1);
    Serial.println(useLead() ? F(" lead on)") : F(" lead off)"));
  }

  posA = tA;
  posB = tB;

  // Final approach: keep nudging (forward only) until both are within FINAL_TOL_MM.
  if (useLead()) {
    unsigned long tf = millis();
    while (millis() - tf < FINAL_TIMEOUT_MS) {
      fbSample(fA, fB);
      float eA = posA - fA, eB = posB - fB;
      if (fabs(eA) < FINAL_TOL_MM && fabs(eB) < FINAL_TOL_MM) break;
      writeA(posA + leadFor(dirA, eA, KP_LEAD_A));
      writeB(posB + leadFor(dirB, eB, KP_LEAD_B));
      delay(TICK_MS);
    }
  }
  writeA(posA);
  writeB(posB);
  return settle();
}

// ================================================================ TEST CONSOLE
// Type into the Serial Monitor (115200, Newline) while a menu screen is showing:
//   run <mL> <A%> <mL/s>   dispense now, e.g.  run 3 50 0.5   (A% = share of syringe A)
//   home                   home both (no button press needed afterwards)
//   ka <x> / kb <x>        lead gain for A / B          e.g.  kb 2.5
//   lm <mm>                lead cap                     e.g.  lm 3
//   lead on|off            lead correction on/off
//   log on|off             "settled" line after each move on/off (SCORE line is always printed)
//   show                   print current settings and remaining volume
bool serialHome = false;

// Tiny "12.5" parser - the library parseNum() costs ~1 KB of flash we don't have.
float parseNum(const char* p) {
  float v = 0, scale = 0;
  bool neg = (*p == '-');
  if (neg || *p == '+') p++;
  for (; *p; p++) {
    if (*p == '.') { scale = 1; continue; }
    if (*p < '0' || *p > '9') break;
    if (scale > 0) { scale *= 0.1; v += (*p - '0') * scale; }
    else v = v * 10 + (*p - '0');
  }
  return neg ? -v : v;
}
char cmdBuf[32];
uint8_t cmdLen = 0;

void showSettings() {
  Serial.print(F("kA ")); Serial.print(KP_LEAD_A, 2);
  Serial.print(F("  kB ")); Serial.print(KP_LEAD_B, 2);
  Serial.print(F("  lead max ")); Serial.print(LEAD_MAX_MM, 2);
  Serial.print(useLead() ? F("  lead ON") : F("  lead OFF"));
  Serial.print(FEEDBACK_DEBUG ? F("  log ON") : F("  log OFF"));
  Serial.print(F("  | remaining A ")); Serial.print(remainingMl(posA), 2);
  Serial.print(F(" mL, B ")); Serial.print(remainingMl(posB), 2); Serial.println(F(" mL"));
}

// Returns true if it changed `state` (the caller's menu loop must then break).
bool handleCommand(char* line) {
  char* c  = strtok(line, " ");
  if (!c) return false;
  char* a1 = strtok(NULL, " ");
  char* a2 = strtok(NULL, " ");
  char* a3 = strtok(NULL, " ");

  if (!strcmp(c, "ka") && a1) { KP_LEAD_A = constrain(parseNum(a1), 0, 6); showSettings(); }
  else if (!strcmp(c, "kb") && a1) { KP_LEAD_B = constrain(parseNum(a1), 0, 6); showSettings(); }
  else if (!strcmp(c, "lm") && a1) { LEAD_MAX_MM = constrain(parseNum(a1), 0, 6); showSettings(); }
  else if (!strcmp(c, "lead") && a1) { ENABLE_LEAD_CORRECTION = !strcmp(a1, "on"); showSettings(); }
  else if (!strcmp(c, "log") && a1)  { FEEDBACK_DEBUG = !strcmp(a1, "on"); showSettings(); }
  else if (!strcmp(c, "show")) showSettings();
  else if (!strcmp(c, "home")) { serialHome = true; state = HOMING; return true; }
  else if (!strcmp(c, "run") && a1 && a2 && a3) {
    baseMaterial = 'A';
    vol10 = constrain((int)(parseNum(a1) * 10 + 0.5), VOL_MIN_10, maxVol10());
    int pMin, pMax;
    ratioLimits(pMin, pMax);
    basePercent = constrain((int)parseNum(a2), pMin, pMax);
    flow100 = constrain((int)(parseNum(a3) * 100 + 0.5), FLOW_MIN_100, maxFlow100());
    Serial.print(F("run: ")); Serial.print(vol10 / 10.0, 1); Serial.print(F(" mL, A "));
    Serial.print(basePercent); Serial.print(F("%, ")); Serial.print(flow100 / 100.0, 2);
    Serial.println(F(" mL/s (after limits)"));
    state = RUN_CYCLE;
    return true;
  }
  else { Serial.print(F("? ")); Serial.println(c); }
  return false;
}

bool pollSerial() {
  while (Serial.available()) {
    char ch = Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (cmdLen) {
        cmdBuf[cmdLen] = 0;
        cmdLen = 0;
        if (handleCommand(cmdBuf)) return true;
      }
    } else if (cmdLen < sizeof(cmdBuf) - 1) {
      cmdBuf[cmdLen++] = tolower(ch);
    }
  }
  return false;
}

// ================================================================ PARK / READY
bool parked = true;

// Wait until both feedback readings stop changing (on the end stop), up to timeoutMs.
void waitStill(unsigned long timeoutMs) {
  unsigned long t0 = millis();
  float lA = measuredA(), lB = measuredB();
  uint8_t still = 0;
  while (millis() - t0 < timeoutMs) {
    delay(150);
    float a = measuredA(), b = measuredB();
    if (fabs(a - lA) < 0.15 && fabs(b - lB) < 0.15) { if (++still >= 4) break; }
    else still = 0;
    lA = a; lB = b;
  }
}

// PARK: 0 % duty = fully retracted end of the pen. Used by reset, power-up and "home".
void finishHome() {
  OCR1A = 0;
  OCR1B = 0;
  if (ENABLE_FEEDBACK_MONITORING) {
    waitStill(15000);
    Serial.print(F("Parked: A at ")); Serial.print(measuredA(), 2);
    Serial.print(F(" mm, B at ")); Serial.print(measuredB(), 2); Serial.println(F(" mm (from READY)"));
  } else {
    delay((unsigned long)(HOME_OFFSET_MM / BOOT_SPEED_MMPS * 1000.0) + 1000);
  }
  posA = posB = -HOME_OFFSET_MM;
  parked = true;
}

// PARK -> READY before the first dispense after a park. Not counted as dispensed volume.
// Lead correction pushes it through the ~5.5 mm dead zone; ends within FINAL_TOL_MM of 0.
void goReady() {
  if (!parked) return;
  Serial.println(F("Moving to READY (prime)..."));
  moveBoth(0, 0, (unsigned long)(HOME_OFFSET_MM / HOMING_SPEED_MMPS * 1000.0), "Priming");
  posA = posB = 0;
  parked = false;
}

// Reset / power-up: a short 2 % pulse train first (see BOOT_PWM_MM), then park.
unsigned long bootMs = 0;

void bootHome() {
  showMessage("Homing...");
  while (millis() - bootMs < BOOT_PWM_MS) delay(20);
  if (!ENABLE_FEEDBACK_MONITORING) delay((unsigned long)(MAX_TRAVEL_MM / BOOT_SPEED_MMPS * 1000.0));
  finishHome();
}

// ================================================================ SETUP
void setup() {
  pwmInit();
  posA = posB = -HOME_OFFSET_MM;          // parked
  OCR1A = mmToCounts(BOOT_PWM_MM);        // 2 % pulse train from the first ms (PWM-mode lock),
  OCR1B = mmToCounts(BOOT_PWM_MM);        // bootHome() drops to 0 % (fully retracted) after 2.5 s
  bootMs = millis();

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT,  INPUT_PULLUP);
  pinMode(ENC_BTN, INPUT_PULLUP);
  encPrev = ((digitalRead(ENC_CLK) & 1) << 1) | (digitalRead(ENC_DT) & 1);
  attachInterrupt(digitalPinToInterrupt(ENC_CLK), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_DT),  encoderISR, CHANGE);

  Serial.begin(115200);
  Wire.begin();

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("OLED not found"));
    while (true);
  }
  Serial.println(F("\n==== DUAL FLUID MIXING SYSTEM v2 ===="));
  Serial.println(F("Console: run home ka kb lm lead log show"));
}

// ================================================================ LOOP
void loop() {
  int d;

  switch (state) {

    case WELCOME:
      showMessage("Quixotix", "Dual Fluid Mixing", "System");
      delay(2000);                         // actuators travel to 8 mm meanwhile
      bootHome();
      state = SET_VOLUME;
      break;

    // ------------------------------------------------ SET VOLUME
    case SET_VOLUME: {
      int vMax = maxVol10();
      if (vMax < VOL_MIN_10) {
        Serial.println(F("Syringes empty."));
        showMessage("Syringes empty", "Homing...");
        delay(1500);
        state = HOMING;
        break;
      }
      vol10 = constrain(vol10, VOL_MIN_10, vMax);
      Serial.println(F("\nSet TOTAL VOLUME (mL). Long-press = home for refill."));
      showNumber("Set Volume", vol10 / 10.0, 1, "ml", "hold: home");
      encoderTake(1);                                   // drop clicks from the previous screen

      while (true) {
        if ((d = encoderTake(5)) != 0) {
          vol10 = constrain(vol10 + d * VOL_STEP_10, VOL_MIN_10, vMax);
          Serial.print(F("Volume: ")); Serial.println(vol10 / 10.0, 1);
          showNumber("Set Volume", vol10 / 10.0, 1, "ml", "hold: home");
        }
        if (pollSerial()) break;
        Btn b = readButton();
        if (b == BTN_SHORT) { state = SET_BASE; break; }
        if (b == BTN_LONG)  { state = HOMING;   break; }
      }
      break;
    }

    // ------------------------------------------------ SET BASE
    case SET_BASE:
      Serial.println(F("\nSelect BASE MATERIAL (A/B)"));
      showMessage("Base Material", baseMaterial == 'A' ? "A" : "B");
      encoderTake(1);
      while (true) {
        if ((d = encoderTake(1)) != 0) {
          if (d & 1) baseMaterial = (baseMaterial == 'A') ? 'B' : 'A';   // odd number of clicks toggles
          Serial.print(F("Base: ")); Serial.println(baseMaterial);
          showMessage("Base Material", baseMaterial == 'A' ? "A" : "B");
        }
        if (pollSerial()) break;
        if (readButton() != BTN_NONE) { state = SET_RATIO; break; }
      }
      break;

    // ------------------------------------------------ SET RATIO
    case SET_RATIO: {
      int pMin, pMax;
      ratioLimits(pMin, pMax);
      basePercent = constrain(basePercent, pMin, pMax);
      Serial.print(F("\nSet BASE % (allowed ")); Serial.print(pMin);
      Serial.print(F("..")); Serial.print(pMax); Serial.println(F(")"));

      char l2[20], l3[20];
      char other = (baseMaterial == 'A') ? 'B' : 'A';
      fmtShare(l2, baseMaterial, basePercent);
      fmtShare(l3, other, 100 - basePercent);
      showMessage("Set Ratio", l2, l3);
      encoderTake(1);

      while (true) {
        if ((d = encoderTake(1)) != 0) {
          basePercent = constrain(basePercent + d * RATIO_STEP, pMin, pMax);
          Serial.print(F("Base ")); Serial.print(baseMaterial);
          Serial.print(F(": ")); Serial.println(basePercent);
          fmtShare(l2, baseMaterial, basePercent);
          fmtShare(l3, other, 100 - basePercent);
          showMessage("Set Ratio", l2, l3);
        }
        if (pollSerial()) break;
        if (readButton() != BTN_NONE) { state = SET_FLOW_RATE; break; }
      }
      break;
    }

    // ------------------------------------------------ SET FLOW RATE
    case SET_FLOW_RATE: {
      int fMax = maxFlow100();
      flow100 = constrain(flow100, FLOW_MIN_100, fMax);
      char hint[16], num[8];
      dtostrf(fMax / 100.0, 1, 2, num);
      strcpy(hint, "max "); strcat(hint, num);
      Serial.print(F("\nSet FLOW RATE (mL/s), max for this ratio ")); Serial.println(fMax / 100.0, 2);
      showNumber("Flow Rate", flow100 / 100.0, 2, "ml/s", hint);
      encoderTake(1);

      while (true) {
        if ((d = encoderTake(5)) != 0) {
          flow100 = constrain(flow100 + d * FLOW_STEP_100, FLOW_MIN_100, fMax);
          Serial.print(F("Flow: ")); Serial.println(flow100 / 100.0, 2);
          showNumber("Flow Rate", flow100 / 100.0, 2, "ml/s", hint);
        }
        if (pollSerial()) break;
        if (readButton() != BTN_NONE) { state = RUN_CYCLE; break; }
      }
      break;
    }

    // ------------------------------------------------ RUN
    case RUN_CYCLE: {
      goReady();                             // first dispense after a park: PARK -> READY
      float v = vol10 / 10.0;
      float rA, rB;
      shareFractions(rA, rB);
      float strokeA = v * rA * MM_PER_ML;
      float strokeB = v * rB * MM_PER_ML;

      float durS   = v / (flow100 / 100.0);
      float minDur = max(strokeA, strokeB) / MAX_SPEED_MMPS;   // safety net
      if (durS < minDur) durS = minDur;

      Serial.print(F("\nDispensing ")); Serial.print(v, 1);
      Serial.print(F(" mL  A ")); Serial.print(v * rA, 2);
      Serial.print(F(" / B ")); Serial.print(v * rB, 2);
      Serial.print(F(" mL over ")); Serial.print(durS, 1); Serial.println(F(" s"));

      bool ok = moveBoth(posA + strokeA, posB + strokeB,
                         (unsigned long)(durS * 1000.0), "Dispensing");
      Serial.println(ok ? F("Cycle complete.") : F("Cycle aborted."));
      Serial.print(F("Remaining A ")); Serial.print(remainingMl(posA), 2);
      Serial.print(F(" mL, B ")); Serial.print(remainingMl(posB), 2); Serial.println(F(" mL"));
      if (ok) {
        showMessage("Done");
        delay(800);
      }
      state = SET_VOLUME;   // SET_VOLUME triggers homing if both are empty
      break;
    }

    // ------------------------------------------------ HOMING
    case HOMING: {
      Serial.println(F("Homing for refill..."));
      // Smooth ramp back to READY, then 0 % for the last part (the actuator can't follow
      // a ramp below ~5.5 mm commanded anyway). Ends exactly like reset.
      if (!parked) {
        float far = max(posA, posB);
        moveBoth(0, 0, (unsigned long)(far / HOMING_SPEED_MMPS * 1000.0), "Homing");
      }
      finishHome();                                 // PARK: same end state as reset
      Serial.println(F("Homed. Ready for refill."));
      if (serialHome) {
        serialHome = false;               // started from the console: no button needed
      } else {
        showMessage("Homed", "refill, then", "press button");
        waitForPress();
      }
      state = SET_VOLUME;
      break;
    }
  }
}
