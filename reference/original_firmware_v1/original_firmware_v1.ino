#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 32

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

//////////////////// PINS ////////////////////
const uint8_t PWM_A = 9;
const uint8_t PWM_B = 10;

const float ACTUATOR_CAPACITY_ML = 72.0;

const uint8_t ENC_CLK = 2;
const uint8_t ENC_DT  = 3;
const uint8_t ENC_BTN = 4;

////////////////// ACTUATOR //////////////////
const float STROKE_MM = 180.0;
const float MIN_MM = 0;
const float MAX_MM = 132;

const float MM_PER_ML = 1.9;
const float MAX_RESERVOIR_ML = 150;

const int PWM_MIN = (MIN_MM / STROKE_MM) * 255.0;
const int PWM_MAX = (MAX_MM / STROKE_MM) * 255.0;

////////////////// STATE /////////////////////
enum State {
  WELCOME,
  SET_VOLUME,
  SET_BASE,
  SET_RATIO,
  RUN_CYCLE
};

State state = WELCOME;

////////////////// USER //////////////////////
int totalVolumeML = 1;
char baseMaterial = 'A';
int basePercent = 50;

////////////////// CUMULATIVE ////////////////
float cumulativeStrokeA = 0;
float cumulativeStrokeB = 0;
float cumulativeVolume  = 0;

////////////////// MOTION ////////////////////
int currentPWM_A = PWM_MIN;
int currentPWM_B = PWM_MIN;
int targetPWM_A  = PWM_MIN;
int targetPWM_B  = PWM_MIN;

const int SLEW_STEP = 2;

////////////////// ENCODER ///////////////////
int lastCLK;
bool lastBtn = HIGH;

bool encoderMoved(int &dir) {
  int clk = digitalRead(ENC_CLK);
  if (clk != lastCLK && clk == LOW) {
    dir = (digitalRead(ENC_DT) != clk) ? 1 : -1;
    lastCLK = clk;
    return true;
  }
  lastCLK = clk;
  return false;
}

bool buttonPressed() {
  bool btn = digitalRead(ENC_BTN);
  if (lastBtn == HIGH && btn == LOW) {
    delay(500);
    lastBtn = btn;
    return true;
  }
  lastBtn = btn;
  return false;
}

////////////////// DISPLAY HELPERS //////////////////

void showMessage(const char* line1, const char* line2 = "", const char* line3 = "") {
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(20,0);
  display.println(line1);
  display.setCursor(20,10);
  display.println(line2);
  display.setCursor(20,20);
  display.println(line3);
  display.display();
}

float uiVolume(float actualValue) {
  return (actualValue * 30.0) / 150.0;
}


////////////////// SETUP /////////////////////

void setup() {

  pinMode(PWM_A, OUTPUT);
  pinMode(PWM_B, OUTPUT);

  pinMode(ENC_CLK, INPUT_PULLUP);
  pinMode(ENC_DT, INPUT_PULLUP);
  pinMode(ENC_BTN, INPUT_PULLUP);

  lastCLK = digitalRead(ENC_CLK);

  Serial.begin(115200);

  Wire.begin();

  if(!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("OLED not found"));
    while(true);
  }

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.display();

  delay(300);

  analogWrite(PWM_A, PWM_MIN);
  analogWrite(PWM_B, PWM_MIN);
}

////////////////// MOVE FUNCTION //////////////////

//void moveToTargets() {
//
//  while (currentPWM_A != targetPWM_A || currentPWM_B != targetPWM_B) {
//
//    if (abs(currentPWM_A - targetPWM_A) <= SLEW_STEP)
//      currentPWM_A = targetPWM_A;
//    else if (currentPWM_A < targetPWM_A)
//      currentPWM_A += SLEW_STEP;
//    else
//      currentPWM_A -= SLEW_STEP;
//
//    if (abs(currentPWM_B - targetPWM_B) <= SLEW_STEP)
//      currentPWM_B = targetPWM_B;
//    else if (currentPWM_B < targetPWM_B)
//      currentPWM_B += SLEW_STEP;
//    else
//      currentPWM_B -= SLEW_STEP;
//
//    analogWrite(PWM_A, currentPWM_A);
//    analogWrite(PWM_B, currentPWM_B);
//
//    showMessage("Dispensing", "the mixture");
//
//    delay(15);
//  }
//}


////////////////// DISTRIBUTED MIXING MOVE //////////////////

//void moveToTargets() {
//
//  int deltaA = abs(targetPWM_A - currentPWM_A);
//  int deltaB = abs(targetPWM_B - currentPWM_B);
//
//  int dirA = (targetPWM_A >= currentPWM_A) ? 1 : -1;
//  int dirB = (targetPWM_B >= currentPWM_B) ? 1 : -1;
//
//  // Total movement resolution
//  int totalSteps = max(deltaA, deltaB);
//
//  // Safety check
//  if (totalSteps == 0) return;
//
//  // Error accumulators
//  long errorA = 0;
//  long errorB = 0;
//
//  for (int step = 0; step < totalSteps; step++) {
//
//    // Accumulate proportional errors
//    errorA += deltaA;
//    errorB += deltaB;
//
//    // Decide whether A should move
//    if (errorA >= totalSteps) {
//
//      currentPWM_A += dirA;
//
//      currentPWM_A = constrain(currentPWM_A, PWM_MIN, PWM_MAX);
//
//      analogWrite(PWM_A, currentPWM_A);
//
//      errorA -= totalSteps;
//    }
//
//    // Decide whether B should move
//    if (errorB >= totalSteps) {
//
//      currentPWM_B += dirB;
//
//      currentPWM_B = constrain(currentPWM_B, PWM_MIN, PWM_MAX);
//
//      analogWrite(PWM_B, currentPWM_B);
//
//      errorB -= totalSteps;
//    }
//
//    showMessage("Dispensing", "the mixture");
//
//    delay(15);
//  }
//}


////////////////// SYNCHRONIZED MIXING MOVE //////////////////

void moveToTargets() {

  int deltaA = abs(targetPWM_A - currentPWM_A);
  int deltaB = abs(targetPWM_B - currentPWM_B);

  int dirA = (targetPWM_A >= currentPWM_A) ? 1 : -1;
  int dirB = (targetPWM_B >= currentPWM_B) ? 1 : -1;

//  int totalSteps = max(deltaA, deltaB);
int totalSteps = max(deltaA, deltaB) * 3;
  if (totalSteps == 0) return;

  float stepA = (float)deltaA / totalSteps;
  float stepB = (float)deltaB / totalSteps;

  float accumulatorA = 0;
  float accumulatorB = 0;

  for (int i = 0; i < totalSteps; i++) {

    accumulatorA += stepA;
    accumulatorB += stepB;

    int moveA = (int)accumulatorA;
    int moveB = (int)accumulatorB;

    accumulatorA -= moveA;
    accumulatorB -= moveB;

    currentPWM_A += (moveA * dirA);
    currentPWM_B += (moveB * dirB);

    currentPWM_A = constrain(currentPWM_A, PWM_MIN, PWM_MAX);
    currentPWM_B = constrain(currentPWM_B, PWM_MIN, PWM_MAX);

    analogWrite(PWM_A, currentPWM_A);
    analogWrite(PWM_B, currentPWM_B);

    showMessage("Dispensing", "the mixture");

    delay(5);
  }

  // Force exact final target
  currentPWM_A = targetPWM_A;
  currentPWM_B = targetPWM_B;

  analogWrite(PWM_A, currentPWM_A);
  analogWrite(PWM_B, currentPWM_B);

  int settleTime = max(deltaA, deltaB) * 20;
  delay(settleTime);
}
////////////////// LOOP /////////////////////

void loop() {

  int dir = 0;

  switch (state) {

    case WELCOME:

      Serial.println(F("\n==== DUAL FLUID MIXING SYSTEM ===="));
      showMessage("Quixotix","Dual Fluid Mixing","System");

      delay(2000);

      state = SET_VOLUME;
      break;

//////////////////// SET VOLUME ////////////////////

    case SET_VOLUME:

      Serial.println(F("\nSet TOTAL VOLUME (ml)"));

      display.clearDisplay();
      display.setCursor(20,0);
      display.println("Set Volume");
      display.setCursor(20,10);
//      display.print(totalVolumeML);
display.print(uiVolume(totalVolumeML), 1);
      
      display.println(" ml");
      display.display();

      while (true) {

        float remaining = MAX_RESERVOIR_ML - cumulativeVolume;

        if (remaining <= 0) {
          Serial.println(F("Reservoir empty."));
          state = RUN_CYCLE;
          break;
        }

        if (encoderMoved(dir)) {

          totalVolumeML += dir;
          totalVolumeML = constrain(totalVolumeML, 1, remaining);

          Serial.print(F("Total Volume: "));
          Serial.println(totalVolumeML);

          display.clearDisplay();
          display.setCursor(20,0);
          display.println("Set Volume");
          display.setCursor(20,10);
//          display.print(totalVolumeML);
display.print(uiVolume(totalVolumeML), 1);
          display.println(" ml");
          display.display();
        }

        if (buttonPressed()) {
          state = SET_BASE;
          break;
        }
      }

      break;

//////////////////// SET BASE ////////////////////

    case SET_BASE:

      Serial.println(F("\nSelect BASE MATERIAL (A/B)"));

      display.clearDisplay();
      display.setCursor(20,0);
      display.println("Base Material");
      display.setCursor(20,10);
      display.println(baseMaterial);
      display.display();

      while (true) {

        if (encoderMoved(dir)) {

          baseMaterial = (baseMaterial == 'A') ? 'B' : 'A';

          Serial.print(F("Base: "));
          Serial.println(baseMaterial);

          display.clearDisplay();
          display.setCursor(20,0);
          display.println("Base Material");
          display.setCursor(20,10);
          display.println(baseMaterial);
          display.display();
        }

        if (buttonPressed()) {
          state = SET_RATIO;
          break;
        }
      }

      break;

//////////////////// SET RATIO ////////////////////

    case SET_RATIO:

      Serial.println(F("\nSet BASE %"));

      display.clearDisplay();
      display.setCursor(20,0);
      display.println("Set Ratio");
      display.setCursor(20,10);
      display.print(basePercent);
      display.println("%");
      display.display();

      while (true) {

        if (encoderMoved(dir)) {

//          basePercent += dir * 5;
//          basePercent = constrain(basePercent, 0, 100);

float usedA = cumulativeStrokeA / MM_PER_ML;
float usedB = cumulativeStrokeB / MM_PER_ML;

float remainingA = ACTUATOR_CAPACITY_ML - usedA;
float remainingB = ACTUATOR_CAPACITY_ML - usedB;

float maxPercent;

if (baseMaterial == 'A') {
  maxPercent = (remainingA / totalVolumeML) * 100.0;
}
else {
  maxPercent = (remainingB / totalVolumeML) * 100.0;
}

maxPercent = constrain(maxPercent, 0, 100);

basePercent += dir * 5;
basePercent = constrain(basePercent, 0, maxPercent);

          Serial.print(F("Base "));
          Serial.print(baseMaterial);
          Serial.print(F(": "));
          Serial.println(basePercent);

          display.clearDisplay();
          display.setCursor(20,0);
          display.println("Set Ratio");
          display.setCursor(20,10);
          display.print(basePercent);
          display.println("%");
          display.display();
        }

        if (buttonPressed()) {
          state = RUN_CYCLE;
          break;
        }
      }

      break;

//////////////////// RUN CYCLE ////////////////////

    case RUN_CYCLE: {

      Serial.println(F("\nRunning dispense cycle..."));
      showMessage("Dispensing", "the mixture");

      float totalStroke = totalVolumeML * MM_PER_ML;

      float ratioA = basePercent / 100.0;
      float ratioB = 1.0 - ratioA;

      if (baseMaterial == 'B') {
        float temp = ratioA;
        ratioA = ratioB;
        ratioB = temp;
      }

//      float strokeA = totalStroke * ratioA;
//      float strokeB = totalStroke * ratioB;

//////////////// OVERFLOW LOGIC //////////////////

// Requested volumes
float volumeA = totalVolumeML * ratioA;
float volumeB = totalVolumeML * ratioB;

// Already used volumes
float usedA = cumulativeStrokeA / MM_PER_ML;
float usedB = cumulativeStrokeB / MM_PER_ML;

// Remaining capacities
float remainingA = ACTUATOR_CAPACITY_ML - usedA;
float remainingB = ACTUATOR_CAPACITY_ML - usedB;

remainingA = max(0.0f, remainingA);
remainingB = max(0.0f, remainingB);

// Overflow from A to B
if (volumeA > remainingA) {
  float overflow = volumeA - remainingA;
  volumeA = remainingA;
  volumeB += overflow;
}

// Overflow from B to A
if (volumeB > remainingB) {
  float overflow = volumeB - remainingB;
  volumeB = remainingB;
  volumeA += overflow;
}

// Final clamp
volumeA = min(volumeA, ACTUATOR_CAPACITY_ML - usedA);
volumeB = min(volumeB, ACTUATOR_CAPACITY_ML - usedB);

// Convert to stroke
float strokeA = volumeA * MM_PER_ML;
float strokeB = volumeB * MM_PER_ML;

      cumulativeStrokeA += strokeA;
      cumulativeStrokeB += strokeB;
      cumulativeVolume  += totalVolumeML;

      float finalA = constrain(MIN_MM + cumulativeStrokeA, MIN_MM, MAX_MM);
      float finalB = constrain(MIN_MM + cumulativeStrokeB, MIN_MM, MAX_MM);

      targetPWM_A = (finalA / STROKE_MM) * 255.0;
      targetPWM_B = (finalB / STROKE_MM) * 255.0;

      moveToTargets();

      Serial.println(F("Cycle complete."));

//      if (cumulativeVolume >= MAX_RESERVOIR_ML)
float remA = ACTUATOR_CAPACITY_ML - (cumulativeStrokeA / MM_PER_ML);
float remB = ACTUATOR_CAPACITY_ML - (cumulativeStrokeB / MM_PER_ML);

if (remA <= 0 && remB <= 0)
      {

        Serial.println(F("Reservoir empty."));
        showMessage("Reservoir Empty", "Auto Homing...");

        delay(8000);

        cumulativeStrokeA = 0;
        cumulativeStrokeB = 0;
        cumulativeVolume  = 0;

        targetPWM_A = PWM_MIN;
        targetPWM_B = PWM_MIN;

        moveToTargets();

        Serial.println(F("System reset for refill."));
      }

      state = SET_VOLUME;
      break;
    }
  }
}