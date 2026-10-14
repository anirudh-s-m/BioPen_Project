/*
 * Biopen - single L12-I actuator automatic self-test (Arduino Uno bench setup)
 *
 * Wiring (see docs/single_actuator_bench_test.md):
 *   Blue -> D9, Purple -> A1, Red -> battery/supply +, Black -> supply - AND Uno GND.
 *   Green, White unconnected. Uno powered from USB.
 *
 * Serial 115200, Newline. Upload, THEN connect (or re-plug) the actuator supply so the
 * actuator sees the PWM pulse train at its power-up, then send 'g' to run all tests.
 *
 * Tests (all positions are raw commanded mm, 0..100, same as the bring-up sketch):
 *   1. NOISE  - feedback noise at rest, single samples vs 36-sample average
 *   2. CAL    - 8 / 80 mm calibration, then linearity up and down (backlash/hysteresis)
 *   3. SPEED  - 8 -> 58 mm extend and 58 -> 8 mm retract, 20-80 % speed
 *   4. DZ     - dead zone table 0..15 mm from fully retracted
 *   5. TRK    - 20 mm ramp at 1 mm/s, lag statistics (stop-start behaviour)
 * Ends commanded to 2 mm (2 % duty, near fully retracted).
 */

const uint8_t  PWM_A   = 9;       // OC1A -> Blue
const uint8_t  FB_A    = A1;      // Purple
const float    STROKE_MM = 100.0;
const uint16_t PWM_TOP   = 15999; // 16 MHz / 16000 = 1 kHz
const float    LO_MM = 8.0, HI_MM = 80.0;

float cmd = 0;
float rawLo = 729.6, cpm = -6.731; // raw at LO_MM and counts per mm (bench 2026-10-14, re-filled by CAL)

void pwmInit() {
  pinMode(PWM_A, OUTPUT);
  TCCR1A = 0; TCCR1B = 0; TCNT1 = 0;
  ICR1 = PWM_TOP; OCR1A = 0;
  TCCR1A = _BV(COM1A1) | _BV(WGM11);                 // fast PWM mode 14, non-inverting
  TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS10);
}

void setPos(float mm) {
  if (mm < 0) mm = 0;
  if (mm > 85) mm = 85;                              // safety limit for this test
  cmd = mm;
  OCR1A = (uint16_t)(mm / STROKE_MM * PWM_TOP + 0.5f);
}

// 36 samples ~= 4 ms = 4 whole PWM periods (same filter as firmware v2)
float readRaw() {
  analogRead(FB_A);
  long s = 0;
  for (uint8_t i = 0; i < 36; i++) s += analogRead(FB_A);
  return s / 36.0;
}

// AVCC measured against the internal 1.1 V bandgap (bandgap tolerance ~ +/-10 %)
float readVcc() {
  ADMUX = _BV(REFS0) | 0x0E;          // AVCC reference, input = 1.1 V bandgap
  delay(5);
  long s = 0;
  for (uint8_t i = 0; i < 16; i++) { ADCSRA |= _BV(ADSC); while (ADCSRA & _BV(ADSC)); s += ADC; }
  analogRead(FB_A);                   // restore normal mux
  return 1.1 * 1023.0 * 16 / s;
}

float rawToMm(float r) { return LO_MM + (r - rawLo) / cpm; }

// stable within 2 counts for 1 s; returns settle time in ms, or 0 on timeout
unsigned long waitSettled(unsigned long timeoutMs) {
  unsigned long t0 = millis(), lastChange = millis();
  float last = readRaw();
  while (millis() - t0 < timeoutMs) {
    delay(100);
    float r = readRaw();
    if (fabs(r - last) > 2) { last = r; lastChange = millis(); }
    else if (millis() - lastChange >= 1000) return lastChange - t0 + 1;
  }
  return 0;
}

void moveAndSettle(float mm) {
  setPos(mm);
  if (!waitSettled(30000)) Serial.println(F("  warning: did not settle in 30 s"));
}

// ------------------------------------------------------------------ tests
void testNoise() {
  Serial.println(F("\n[1] NOISE at rest (commanded 8 mm)"));
  moveAndSettle(LO_MM);
  int mn = 1023, mx = 0; float sum = 0, sq = 0;
  for (int i = 0; i < 200; i++) {
    int v = analogRead(FB_A);
    if (v < mn) mn = v; if (v > mx) mx = v;
    float d = v - 512;                               // offset keeps float precision for the sd
    sum += d; sq += d * d; delayMicroseconds(370);
  }
  float md = sum / 200, var = sq / 200 - md * md;
  float mean = md + 512, sd = sqrt(var > 0 ? var : 0);
  Serial.print(F("  single samples: mean ")); Serial.print(mean, 1);
  Serial.print(F(" min ")); Serial.print(mn); Serial.print(F(" max ")); Serial.print(mx);
  Serial.print(F(" sd ")); Serial.println(sd, 2);
  float amn = 2000, amx = 0;
  for (int i = 0; i < 30; i++) { float a = readRaw(); if (a < amn) amn = a; if (a > amx) amx = a; delay(20); }
  Serial.print(F("  36-avg readings: min ")); Serial.print(amn, 1);
  Serial.print(F(" max ")); Serial.print(amx, 1);
  Serial.print(F(" spread ")); Serial.println(amx - amn, 1);
}

void testCal() {
  Serial.println(F("\n[2] CAL + linearity"));
  moveAndSettle(0); moveAndSettle(LO_MM);
  rawLo = readRaw();
  moveAndSettle(HI_MM);
  float rawHi = readRaw();
  cpm = (rawHi - rawLo) / (HI_MM - LO_MM);
  Serial.print(F("  raw @8mm ")); Serial.print(rawLo, 1);
  Serial.print(F("  raw @80mm ")); Serial.print(rawHi, 1);
  Serial.print(F("  slope ")); Serial.print(cpm, 3); Serial.println(F(" counts/mm"));
  if (fabs(rawHi - rawLo) < 100) {
    Serial.println(F("  !! feedback barely changed: actuator not moving, wrong input mode, or Purple/GND wiring"));
  }
  Serial.println(F("  cmd mm | dir  | raw    | meas mm | err mm"));
  const float pts[] = {8, 20, 32, 44, 56, 68, 80, 68, 56, 44, 32, 20, 8};
  moveAndSettle(0);
  for (uint8_t i = 0; i < sizeof(pts) / sizeof(pts[0]); i++) {
    moveAndSettle(pts[i]);
    float r = readRaw(), m = rawToMm(r);
    Serial.print(F("  ")); Serial.print(pts[i], 0);
    Serial.print(i <= 6 ? F("     | up   | ") : F("     | down | "));
    Serial.print(r, 1); Serial.print(F("  | ")); Serial.print(m, 2);
    Serial.print(F("   | ")); Serial.println(m - pts[i], 2);
  }
}

void speedRun(float from, float to) {
  moveAndSettle(from);
  float d = to - from;
  unsigned long t0 = millis(), t20 = 0, t80 = 0;
  setPos(to);
  while (millis() - t0 < 30000) {
    float p = (rawToMm(readRaw()) - from) / d;     // fraction of travel done
    unsigned long t = millis() - t0;
    if (!t20 && p >= 0.2) t20 = t;
    if (!t80 && p >= 0.8) { t80 = t; break; }
    delay(10);
  }
  unsigned long ts = waitSettled(30000);
  Serial.print(F("  ")); Serial.print(from, 0); Serial.print(F(" -> ")); Serial.print(to, 0);
  if (t20 && t80 && t80 > t20) {
    Serial.print(F(" mm: speed ")); Serial.print(fabs(d) * 0.6 / ((t80 - t20) / 1000.0), 2);
    Serial.print(F(" mm/s, start delay ~")); Serial.print(t20 - (unsigned long)(fabs(d) * 0.2 / 6.5 * 1000));
    Serial.print(F(" ms, settled after ")); Serial.print((t80 + ts) / 1000.0, 1); Serial.println(F(" s"));
  } else {
    Serial.println(F(" mm: did not reach 80 % of travel in 30 s"));
  }
}

void testSpeed() {
  Serial.println(F("\n[3] SPEED (no load) - expect ~4.9 mm/s on 9 V, ~6.5 on 12 V"));
  speedRun(LO_MM, 58);
  delay(3000);
  speedRun(58, LO_MM);
}

void testDeadZone() {
  Serial.println(F("\n[4] DEAD ZONE from fully retracted"));
  moveAndSettle(0);
  float r0 = readRaw();
  Serial.println(F("  cmd mm | moved mm"));
  for (uint8_t c = 1; c <= 15; c++) {
    setPos(c);
    waitSettled(6000);
    Serial.print(F("  ")); Serial.print(c); Serial.print(F("      | "));
    Serial.println((readRaw() - r0) / cpm, 2);
  }
}

void testTrack() {
  const float speed = 1.0, dist = 20.0;
  Serial.println(F("\n[5] TRACK 20 mm ramp at 1 mm/s (lag = cmd - actual)"));
  moveAndSettle(LO_MM);
  float start = rawToMm(readRaw());
  unsigned long dur = (unsigned long)(dist / speed * 1000), t0 = millis(), lastLog = 0;
  float sq = 0, worstLag = -99, worstAhead = 99, lastAct = start;
  int n = 0, stalls = 0; unsigned long stillSince = 0;
  Serial.println(F("  t s  | cmd mm | act mm | lag mm"));
  while (true) {
    unsigned long el = millis() - t0;
    float f = el >= dur ? 1.0 : (float)el / dur;
    float c = LO_MM + dist * f;
    setPos(c);
    float a = rawToMm(readRaw());
    if (el < dur) {
      float lag = c - a;
      sq += lag * lag; n++;
      if (lag > worstLag) worstLag = lag;
      if (lag < worstAhead) worstAhead = lag;
      if (fabs(a - lastAct) > 0.15) { lastAct = a; stillSince = el; }
      else if (el - stillSince > 600) { stalls++; stillSince = el; }   // no motion for 0.6 s
    }
    if (el - lastLog >= 500) {
      lastLog = el;
      Serial.print(F("  ")); Serial.print(el / 1000.0, 1); Serial.print(F("  | "));
      Serial.print(c, 2); Serial.print(F("  | ")); Serial.print(a, 2);
      Serial.print(F("  | ")); Serial.println(c - a, 2);
    }
    if (el >= dur + 2000) break;
    delay(20);
  }
  Serial.print(F("  SCORE rms lag ")); Serial.print(sqrt(sq / n), 2);
  Serial.print(F(" mm, worst lag ")); Serial.print(worstLag, 2);
  Serial.print(F(" mm, worst ahead ")); Serial.print(-worstAhead, 2);
  Serial.print(F(" mm, pauses >0.6 s: ")); Serial.println(stalls);
}

// ------------------------------------------------------------------ kick control experiments
// The internal controller only restarts when ~3 mm behind and then runs at full speed. A "kick"
// jumps the command K mm ahead for T ms (enough to start the motor) and then drops it back to
// the start position so the controller stops again -> one small step per kick.

float mmNow() { return rawToMm(readRaw()); }

float kickOnce(float k, uint16_t t, unsigned long &lat) {
  float start = mmNow();
  lat = 0;
  unsigned long t0 = millis();
  setPos(start + k);
  while (millis() - t0 < t) {
    if (!lat && mmNow() - start > 0.3) lat = millis() - t0;
  }
  setPos(start);
  while (millis() - t0 < t + 1500) {
    if (!lat && mmNow() - start > 0.3) lat = millis() - t0;
  }
  waitSettled(3000);
  return mmNow() - start;
}

void kickSweep() {
  Serial.println(F("\n[K] KICK SWEEP  (step = settled movement, latency = first 0.3 mm of motion)"));
  const float    ks[] = {3.5, 4.5, 6.0};
  const uint16_t ts[] = {60, 120, 200, 300};
  moveAndSettle(20);
  Serial.println(F("  K mm | T ms | step mm | latency ms"));
  for (uint8_t rep = 0; rep < 2; rep++)
    for (uint8_t i = 0; i < 3; i++)
      for (uint8_t j = 0; j < 4; j++) {
        if (mmNow() > 65) moveAndSettle(20);
        unsigned long lat;
        float s = kickOnce(ks[i], ts[j], lat);
        Serial.print(F("  ")); Serial.print(ks[i], 1); Serial.print(F("  | "));
        Serial.print(ts[j]); Serial.print(F("  | ")); Serial.print(s, 2);
        Serial.print(F("    | ")); Serial.println(lat);
        delay(500);
      }
  unsigned long lat;
  float s = kickOnce(10, 1500, lat);
  Serial.print(F("  reference long move K=10 T=1500: step ")); Serial.print(s, 2);
  Serial.print(F(" mm, latency ")); Serial.print(lat); Serial.println(F(" ms"));
}

// Ramp 20 -> 40 mm at spd mm/s. Command follows the target; when lag > trig a kick of K mm for
// T ms is fired, at most one per (T + gap) ms. K = 0 -> plain setpoint following (baseline).
void kickRamp(float k, uint16_t t, float trig, uint16_t gap, float spd) {
  if (spd <= 0 || spd > 5) spd = 1.0;
  const float from = 20, dist = 20;
  Serial.print(F("\n[P] RAMP 20->40 mm at ")); Serial.print(spd, 2);
  Serial.print(F(" mm/s  K ")); Serial.print(k, 1); Serial.print(F(" T ")); Serial.print(t);
  Serial.print(F(" trig ")); Serial.print(trig, 2); Serial.print(F(" gap ")); Serial.println(gap);
  moveAndSettle(0); moveAndSettle(from);
  unsigned long dur = (unsigned long)(dist / spd * 1000), t0 = millis(), lastLog = 0, kStart = 0;
  bool kicking = false; int kicks = 0, n = 0;
  float sq = 0, worstLag = -99, worstAhead = 99;
  Serial.println(F("  t s  | target | act mm | lag mm"));
  while (true) {
    unsigned long now = millis(), el = now - t0;
    float target = from + dist * (el >= dur ? 1.0 : (float)el / dur);
    float m = mmNow(), lag = target - m;
    if (kicking && now - kStart >= t) { kicking = false; setPos(target); }
    if (!kicking) {
      if (k > 0 && lag > trig && now - kStart >= (unsigned long)t + gap) {
        kicking = true; kStart = now; kicks++; setPos(m + k);
      } else {
        setPos(target);
      }
    }
    if (el < dur + 2000) {
      sq += lag * lag; n++;
      if (lag > worstLag) worstLag = lag;
      if (lag < worstAhead) worstAhead = lag;
    }
    if (el - lastLog >= 500) {
      lastLog = el;
      Serial.print(F("  ")); Serial.print(el / 1000.0, 1); Serial.print(F("  | "));
      Serial.print(target, 2); Serial.print(F("  | ")); Serial.print(m, 2);
      Serial.print(F("  | ")); Serial.println(lag, 2);
    }
    if (el >= dur + 2000) break;
    delay(10);
  }
  setPos(from + dist);
  Serial.print(F("  SCORE rms lag ")); Serial.print(sqrt(sq / n), 2);
  Serial.print(F(" mm, worst lag ")); Serial.print(worstLag, 2);
  Serial.print(F(" mm, worst ahead ")); Serial.print(-worstAhead, 2);
  Serial.print(F(" mm, kicks ")); Serial.println(kicks);
}

void runAll() {
  Serial.println(F("\n=== SELF-TEST START ==="));
  unsigned long t0 = millis();
  testNoise();   delay(2000);
  testCal();     delay(5000);
  testSpeed();   delay(5000);
  testDeadZone(); delay(5000);
  testTrack();
  setPos(2.0);
  Serial.print(F("\n=== SELF-TEST DONE in ")); Serial.print((millis() - t0) / 1000); Serial.println(F(" s ==="));
}

void setup() {
  pwmInit();
  setPos(2.0);                 // 2 % pulse train so the actuator locks into PWM mode at power-up
  Serial.begin(115200);
  Serial.setTimeout(300);
  Serial.println(F("\n=== Biopen actuator self-test ==="));
  Serial.println(F("Connect / re-plug the actuator supply NOW, wait 3 s, then send 'g'."));
  Serial.println(F("Commands: g = run all tests, r = read raw feedback, m<mm> = move, v = Uno Vcc,"));
  Serial.println(F("          k = kick sweep, p <K> <T> <trig> <gap> <mm/s> = kick-controlled ramp"));
}

void loop() {
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 'g') runAll();
    else if (c == 'r') { Serial.print(F("cmd ")); Serial.print(cmd, 1); Serial.print(F(" mm  raw ")); Serial.println(readRaw(), 1); }
    else if (c == 'm') { delay(50); setPos(Serial.parseFloat()); Serial.print(F("cmd -> ")); Serial.println(cmd, 1); }
    else if (c == 'k') kickSweep();
    else if (c == 'p') {                     // p <K> <T> <trig> <gap> <mm/s>
      float k = Serial.parseFloat(), t = Serial.parseFloat(), tr = Serial.parseFloat();
      float g = Serial.parseFloat(), s = Serial.parseFloat();
      kickRamp(k, (uint16_t)t, tr, (uint16_t)g, s);
      Serial.println(F("=== P DONE ==="));
    }
    else if (c == 'v') { Serial.print(F("Uno Vcc ~")); Serial.print(readVcc(), 3); Serial.println(F(" V")); }
  }
}
