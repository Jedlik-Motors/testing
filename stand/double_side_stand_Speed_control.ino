// =====================================================
// SPEEDOMETER + DUAL DM860H STAND CONTROL
// Arduino Mega 2560
//
// MOTOR 1  Timer3   PUL D2 (OC3B)   DIR D3   ENA D4
// MOTOR 2  Timer4   PUL D7 (OC4B)   DIR D8   ENA D9
//
// Both motors run CONCURRENTLY, and the moves are NON-BLOCKING:
// loop() keeps polling the speed sensor for the whole stroke.
//
// The axis objects are axis1 / axis2 - NOT A1 / A2, which the Mega
// variant header already defines as the analog pin constants.
// =====================================================

#include <math.h>

// ---------------- SPEED SENSOR ----------------
#define SPEED_PIN 18              // pin 2 is OC3B, pin 7 is OC4B - keep off both
#define PULSES_PER_REV 30
#define WHEEL_CIRCUMFERENCE_M 1.256
#define SAMPLE_INTERVAL 200

// ---------------- DM860H PINS ----------------
const uint8_t M1_PUL = 2;       // OC3B - must stay on D2
const uint8_t M1_DIR = 3;
const uint8_t M1_ENA = 4;

const uint8_t M2_PUL = 7;       // OC4B - must stay on D7
const uint8_t M2_DIR = 8;
const uint8_t M2_ENA = 9;

// Which DIR level drives each stand OUT. Flip one of these if a
// mirrored stand tries to fold the wrong way.
const bool M1_EXTEND_CW = true;
const bool M2_EXTEND_CW = true;

// ---------------- MECHANICS ----------------
const uint32_t MICROSTEP = 2000UL;
const uint32_t GEAR      = 15UL;
const uint32_t STEPS_REV = MICROSTEP * GEAR;

// Travel per stroke. Set this to your real stand travel and use it
// in extendStands()/retractStands() instead of STEPS_REV.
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

bool wasBusy = false;

// =====================================================
//  AXIS ENGINE
// =====================================================
struct Axis {
  volatile uint32_t stepsLeft;
  volatile bool     running;
  uint32_t          total;
  uint32_t          ramp;
  uint32_t          vMax;
  uint8_t           dirPin;
  uint8_t           timer;      // 3 or 4
};

Axis axis1 = { 0, false, 0, 0, 0, M1_DIR, 3 };
Axis axis2 = { 0, false, 0, 0, 0, M2_DIR, 4 };

// ---------------------------------------------------------------------
// Program pulse frequency of one axis. Safe while running.
void setRate(Axis &a, uint32_t hz)
{
  if (hz < 31)      hz = 31;
  if (hz > V_LIMIT) hz = V_LIMIT;

  uint16_t top  = (uint16_t)(TIMER_HZ / hz) - 1;
  uint16_t high = (top + 1) >> 1;
  if (high < 5) high = 5;

  if (a.timer == 3) { OCR3A = top; OCR3B = high; }
  else              { OCR4A = top; OCR4B = high; }
}

// ---------------------------------------------------------------------
// Load an axis and set DIR. Does not start the timer.
static void prime(Axis &a, uint32_t steps, bool cw, uint32_t vmax)
{
  if (steps < 4) steps = 0;

  a.total     = steps;
  a.stepsLeft = steps;
  a.vMax      = vmax;
  a.running   = (steps > 0);

  uint32_t ramp = (uint32_t)(((float)vmax * vmax - (float)V_START * V_START)
                             / (2.0f * ACCEL));
  if (ramp * 2 > steps) ramp = steps / 2;
  a.ramp = ramp;

  digitalWrite(a.dirPin, cw ? HIGH : LOW);
}

// ---------------------------------------------------------------------
// Arm both timers on the same clock edge. Returns immediately.
void startBoth(uint32_t s1, bool cw1, uint32_t v1,
               uint32_t s2, bool cw2, uint32_t v2)
{
  prime(axis1, s1, cw1, v1);
  prime(axis2, s2, cw2, v2);

  delayMicroseconds(50);              // DIR setup time on both drivers

  setRate(axis1, V_START);
  setRate(axis2, V_START);

  uint8_t sreg = SREG;
  cli();

  GTCCR = _BV(TSM) | _BV(PSRSYNC);    // freeze + reset the shared prescaler

  TCNT3 = 0;             TCNT4 = 0;
  TIFR3 = _BV(OCF3B);    TIFR4 = _BV(OCF4B);

  TIMSK3 = axis1.running ? _BV(OCIE3B) : 0;
  TIMSK4 = axis2.running ? _BV(OCIE4B) : 0;

  if (axis1.running) {
    TCCR3A = _BV(COM3B1) | _BV(WGM31) | _BV(WGM30);
    TCCR3B = _BV(WGM33)  | _BV(WGM32) | _BV(CS31);
  }
  if (axis2.running) {
    TCCR4A = _BV(COM4B1) | _BV(WGM41) | _BV(WGM40);
    TCCR4B = _BV(WGM43)  | _BV(WGM42) | _BV(CS41);
  }

  GTCCR = 0;                          // release -> both start together
  SREG = sreg;
}

// ---------------------------------------------------------------------
// Kill both axes right now. Use for e-stop / limit switch.
void stopBoth()
{
  uint8_t sreg = SREG;
  cli();
  TCCR3A = 0; TCCR3B = 0; TIMSK3 = 0;
  TCCR4A = 0; TCCR4B = 0; TIMSK4 = 0;
  axis1.running = false;  axis1.stepsLeft = 0;
  axis2.running = false;  axis2.stepsLeft = 0;
  SREG = sreg;
  digitalWrite(M1_PUL, LOW);
  digitalWrite(M2_PUL, LOW);
}

// ---------------------------------------------------------------------
// One interrupt per pulse, on the falling edge.
ISR(TIMER3_COMPB_vect)
{
  if (--axis1.stepsLeft == 0) {
    TCCR3A = 0;
    TCCR3B = 0;
    TIMSK3 = 0;
    axis1.running = false;
  }
}

ISR(TIMER4_COMPB_vect)
{
  if (--axis2.stepsLeft == 0) {
    TCCR4A = 0;
    TCCR4B = 0;
    TIMSK4 = 0;
    axis2.running = false;
  }
}

// ---------------------------------------------------------------------
// Re-plan one axis' speed. Cheap, call it often.
void service(Axis &a)
{
  noInterrupts();
  uint32_t left = a.stepsLeft;
  bool     go   = a.running;
  interrupts();
  if (!go) return;

  uint32_t done = a.total - left;
  uint32_t v;

  if      (done < a.ramp) v = (uint32_t)sqrt((float)V_START * V_START + 2.0f * ACCEL * done);
  else if (left < a.ramp) v = (uint32_t)sqrt((float)V_START * V_START + 2.0f * ACCEL * left);
  else                    v = a.vMax;

  if (v > a.vMax)  v = a.vMax;
  if (v < V_START) v = V_START;
  setRate(a, v);
}

bool axesBusy()
{
  noInterrupts();
  bool b = axis1.running || axis2.running;
  interrupts();
  return b;
}

// Call this every pass through loop().
void serviceAxes()
{
  service(axis1);
  service(axis2);
}

// =====================================================
//  ECU STYLE STAND ACTIONS  (non-blocking - they return at once)
// =====================================================
void extendStands()
{
  digitalWrite(M1_ENA, LOW);    // verify polarity on your drivers
  digitalWrite(M2_ENA, LOW);

  startBoth(STEPS_REV,  M1_EXTEND_CW, V_MAX_FAST,
            STEPS_REV,  M2_EXTEND_CW, V_MAX_FAST);

  motorsExtended = true;
  Serial.println("EXTENDING...");
}

void retractStands()
{
  digitalWrite(M1_ENA, LOW);
  digitalWrite(M2_ENA, LOW);

  startBoth(STEPS_REV, !M1_EXTEND_CW, V_MAX,
            STEPS_REV, !M2_EXTEND_CW, V_MAX);

  motorsExtended = false;
  Serial.println("RETRACTING...");
}

// ---------------- SETUP ----------------
void setup()
{
  Serial.begin(115200);

  pinMode(SPEED_PIN, INPUT_PULLUP);

  pinMode(M1_PUL, OUTPUT);  digitalWrite(M1_PUL, LOW);
  pinMode(M1_DIR, OUTPUT);  digitalWrite(M1_DIR, LOW);
  pinMode(M1_ENA, OUTPUT);  digitalWrite(M1_ENA, LOW);

  pinMode(M2_PUL, OUTPUT);  digitalWrite(M2_PUL, LOW);
  pinMode(M2_DIR, OUTPUT);  digitalWrite(M2_DIR, LOW);
  pinMode(M2_ENA, OUTPUT);  digitalWrite(M2_ENA, LOW);

  TCCR3A = 0; TCCR3B = 0; TIMSK3 = 0;
  TCCR4A = 0; TCCR4B = 0; TIMSK4 = 0;

  delay(300);

  Serial.println("=== SPEEDOMETER READY (2 AXES) ===");
}

// ---------------- LOOP ----------------
void loop()
{
  // ---- KEEP THE RAMPS FED (does nothing when idle) ----
  serviceAxes();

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

  // ---- ANNOUNCE COMPLETION ----
  bool busy = axesBusy();
  if (wasBusy && !busy) {
    Serial.println(motorsExtended ? "MOTORS EXTENDED" : "MOTORS RETRACTED");
  }
  wasBusy = busy;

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
    if (!busy) {
      if (displaySpeed > SPEED_EXTEND && !motorsExtended) {
        extendStands();
      }
      else if (displaySpeed < SPEED_RETRACT && motorsExtended) {
        retractStands();
      }
    }

    Serial.print("Speed: ");
    Serial.print((int)(displaySpeed + 0.5));
    Serial.print(" km/h | Stands: ");
    Serial.println(motorsExtended ? "EXTENDED" : "RETRACTED");

    lastSampleTime = now;
  }
}

// =====================================================
//  NOTES
//
//  * Timer3 owns pins 2, 3, 5 and Timer4 owns pins 6, 7, 8, so
//    analogWrite() is dead on all six. Pin 3 (OC3C) and pin 8 (OC4C)
//    still work as plain digital outputs because COM3C / COM4C are
//    never enabled. millis() is on Timer0 and is untouched apart from
//    the ~3 us the shared prescaler is held in reset per move start.
//
//  * Two step ISRs now share the CPU. Keep the SUM of both step rates
//    under ~100 kHz.
//
//  * Different travels or speeds per side are fine:
//        startBoth(30000, true,  V_MAX_FAST,
//                  12000, false, V_MAX);
//
//  * stopBoth() is there for a limit switch or e-stop. Nothing calls
//    it yet.
//
//  * The 5 ms edge filter caps the sensor. Two filtered edges per
//    pulse means ~100 pulses/s max, which at 30 PPR and 1.256 m is
//    about 15 km/h before the reading saturates. Drop the filter to
//    1 ms (or move counting onto an INT3 interrupt on pin 18) if you
//    need to read higher than that.
// =====================================================