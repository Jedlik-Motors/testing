// =====================================================
// SPEEDOMETER + DM860H STAND CONTROL
// Arduino Mega 2560
// =====================================================

#include <math.h>

// ---------------- SPEED SENSOR ----------------
#define SPEED_PIN 18              // CHANGED from 2 because pin 2 is OC3B for Timer3 step output
#define PULSES_PER_REV 30
#define WHEEL_CIRCUMFERENCE_M 1.256
#define SAMPLE_INTERVAL 200

// ---------------- DM860H PINS ----------------
const uint8_t PUL_PIN = 2;      // OC3B - must stay on D2
const uint8_t DIR_PIN = 3;
const uint8_t ENA_PIN = 4;

// ---------------- MECHANICS ----------------
const uint32_t MICROSTEP = 2000UL;
const uint32_t GEAR      = 15UL;
const uint32_t STEPS_REV = MICROSTEP * GEAR;

// Use your stand travel here
const uint32_t STEPS_EXTEND = 2000UL;

// ---------------- SPEED THRESHOLDS ----------------
#define SPEED_EXTEND 6.0
#define SPEED_RETRACT 4.0

// ---------------- MOTION PROFILE ----------------
const uint32_t V_START    =    300UL;
const uint32_t V_MAX      =   1000UL;
const uint32_t V_MAX_FAST =   5000UL;
const uint32_t ACCEL      = 400000UL;

// ---------------- TIMER CONSTANTS ----------------
const uint32_t TIMER_HZ = 2000000UL;   // 16 MHz / 8
const uint32_t V_LIMIT  =  200000UL;

// ---------------- SPEED VARIABLES ----------------
uint32_t pulseCount = 0;
uint32_t lastSampleTime = 0;

bool motorsExtended = false;
bool lastSensorState = HIGH;
unsigned long lastEdgeTime = 0;

float rpm = 0;
float speed_kmh = 0;
float displaySpeed = 0;

// ---------------- TIMER MOVE VARIABLES ----------------
volatile uint32_t stepsLeft = 0;
volatile bool running = false;

// ---------------------------------------------------------------------
// Program pulse frequency safely while running
void setRate(uint32_t hz)
{
  if (hz < 31)      hz = 31;
  if (hz > V_LIMIT) hz = V_LIMIT;

  uint16_t top  = (uint16_t)(TIMER_HZ / hz) - 1;
  uint16_t high = (top + 1) >> 1;
  if (high < 5) high = 5;

  OCR3A = top;
  OCR3B = high;
}

// ---------------------------------------------------------------------
void startMove(uint32_t steps, bool cw)
{
  digitalWrite(DIR_PIN, cw ? HIGH : LOW);
  delayMicroseconds(50);

  stepsLeft = steps;
  running   = true;
  setRate(V_START);

  TCNT3  = 0;
  TIFR3  = _BV(OCF3B);
  TIMSK3 = _BV(OCIE3B);
  TCCR3A = _BV(COM3B1) | _BV(WGM31) | _BV(WGM30);
  TCCR3B = _BV(WGM33)  | _BV(WGM32) | _BV(CS31);
}

// ---------------------------------------------------------------------
// One interrupt per pulse on falling edge
ISR(TIMER3_COMPB_vect)
{
  if (--stepsLeft == 0) {
    TCCR3A = 0;
    TCCR3B = 0;
    TIMSK3 = 0;
    running = false;
    digitalWrite(PUL_PIN, LOW);
  }
}

// ---------------------------------------------------------------------
// STANDARD MOVE
void move(uint32_t steps, bool cw)
{
  if (steps < 4) return;

  uint32_t ramp = (uint32_t)(((float)V_MAX * V_MAX - (float)V_START * V_START)
                             / (2.0f * ACCEL));
  if (ramp * 2 > steps) ramp = steps / 2;

  startMove(steps, cw);

  for (;;) {
    noInterrupts();
    uint32_t left = stepsLeft;
    bool go = running;
    interrupts();

    if (!go) break;

    uint32_t done = steps - left;
    uint32_t v;

    if      (done < ramp) v = (uint32_t)sqrt((float)V_START * V_START + 2.0f * ACCEL * done);
    else if (left < ramp) v = (uint32_t)sqrt((float)V_START * V_START + 2.0f * ACCEL * left);
    else                  v = V_MAX;

    if (v > V_MAX)   v = V_MAX;
    if (v < V_START) v = V_START;
    setRate(v);
  }
}

// ---------------------------------------------------------------------
// FAST MOVE
void moveFast(uint32_t steps, bool cw)
{
  if (steps < 4) return;

  uint32_t ramp = (uint32_t)(((float)V_MAX_FAST * V_MAX_FAST - (float)V_START * V_START)
                             / (2.0f * ACCEL));
  if (ramp * 2 > steps) ramp = steps / 2;

  startMove(steps, cw);

  for (;;) {
    noInterrupts();
    uint32_t left = stepsLeft;
    bool go = running;
    interrupts();

    if (!go) break;

    uint32_t done = steps - left;
    uint32_t v;

    if      (done < ramp) v = (uint32_t)sqrt((float)V_START * V_START + 2.0f * ACCEL * done);
    else if (left < ramp) v = (uint32_t)sqrt((float)V_START * V_START + 2.0f * ACCEL * left);
    else                  v = V_MAX_FAST;

    if (v > V_MAX_FAST) v = V_MAX_FAST;
    if (v < V_START)    v = V_START;
    setRate(v);
  }
}

// ---------------------------------------------------------------------
// ECU STYLE MOTOR ACTIONS
void extendMotors()
{
  digitalWrite(ENA_PIN, LOW);   // verify polarity on your driver
  moveFast(STEPS_REV, true);
  motorsExtended = true;
  Serial.println("MOTORS EXTENDED");
}

void retractMotors()
{
  digitalWrite(ENA_PIN, LOW);   // verify polarity on your driver
  move(STEPS_REV, true);
  motorsExtended = false;
  Serial.println("MOTORS RETRACTED");
}

// ---------------- SETUP ----------------
void setup()
{
  Serial.begin(115200);

  pinMode(SPEED_PIN, INPUT_PULLUP);

  pinMode(PUL_PIN, OUTPUT);  digitalWrite(PUL_PIN, LOW);
  pinMode(DIR_PIN, OUTPUT);  digitalWrite(DIR_PIN, LOW);
  pinMode(ENA_PIN, OUTPUT);  digitalWrite(ENA_PIN, LOW);

  TCCR3A = 0;
  TCCR3B = 0;
  TIMSK3 = 0;

  delay(300);

  Serial.println("=== SPEEDOMETER READY ===");
}

// ---------------- LOOP ----------------
void loop()
{
  // ---- CLEAN EDGE DETECTION ----
  bool sensorState = digitalRead(SPEED_PIN);

  if (sensorState != lastSensorState) {
    unsigned long nowEdge = millis();

    if (nowEdge - lastEdgeTime > 5) {
      if (sensorState == LOW) {
        pulseCount++;
      }
      lastEdgeTime = nowEdge;
    }

    lastSensorState = sensorState;
  }

  // ---- SAMPLE SPEED ----
  uint32_t now = millis();

  if (now - lastSampleTime >= SAMPLE_INTERVAL) {

    uint32_t pulses = pulseCount;
    pulseCount = 0;

    if (pulses < 2) pulses = 0;

    float pulsesPerSec = pulses * (1000.0 / SAMPLE_INTERVAL);
    rpm = (pulsesPerSec / PULSES_PER_REV) * 60.0;
    speed_kmh = rpm * WHEEL_CIRCUMFERENCE_M * 60.0 / 1000.0;

    if (speed_kmh < 3) speed_kmh = 0;
    if (speed_kmh > 120) speed_kmh = displaySpeed;

    displaySpeed = displaySpeed * 0.85 + speed_kmh * 0.15;

    // ---- MOTOR CONTROL ----
    if (!running) {
      if (displaySpeed > SPEED_EXTEND && !motorsExtended) {
        extendMotors();
      }
      else if (displaySpeed < SPEED_RETRACT && motorsExtended) {
        retractMotors();
      }
    }

    Serial.print("Speed: ");
    Serial.print((int)(displaySpeed + 0.5));
    Serial.print(" km/h | Motors: ");
    Serial.println(motorsExtended ? "EXTENDED" : "RETRACTED");

    lastSampleTime = now;
  }
}