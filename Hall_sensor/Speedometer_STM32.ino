
#include <Arduino.h>

// =====================================================
// HUB MOTOR SPEEDOMETER - STM32G474RE
// =====================================================

// ---------------- USER CALIBRATION ----------------
#define SPEED_PIN PB4
#define PULSES_PER_REV 30
#define WHEEL_CIRCUMFERENCE_M 1.256

// ---------------- TIMING ----------------
#define SAMPLE_INTERVAL 200

// ---------------- GLOBALS ----------------
volatile uint32_t pulseCount = 0;

uint32_t lastSampleTime = 0;

float rpm = 0.0;
float speed_kmh = 0.0;
float displaySpeed = 0.0;

// ---------------- INTERRUPT ----------------
void pulseISR()
{
  pulseCount++;
}

// ---------------- SETUP ----------------
void setup()
{
  Serial.begin(115200);

  pinMode(SPEED_PIN, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(SPEED_PIN),
    pulseISR,
    RISING
  );

  Serial.println("================================");
  Serial.println(" STM32G474RE HUB SPEEDOMETER");
  Serial.println("================================");
  Serial.println("Speed sensor: PB4");
  Serial.println("Pulses per revolution: 30");
  Serial.println("Sampling interval: 200 ms");
  Serial.println("System READY");
}

// ---------------- MAIN LOOP ----------------
void loop()
{
  uint32_t now = millis();

  if (now - lastSampleTime >= SAMPLE_INTERVAL)
  {
    // ---- SAFE INTERRUPT READ ----
    noInterrupts();

    uint32_t pulses = pulseCount;
    pulseCount = 0;

    interrupts();

    // ---- PULSES PER SECOND ----
    float pulsesPerSec =
      pulses * (1000.0 / SAMPLE_INTERVAL);

    // ---- RPM ----
    rpm =
      (pulsesPerSec / PULSES_PER_REV) * 60.0;

    // ---- SPEED km/h ----
    speed_kmh =
      rpm * WHEEL_CIRCUMFERENCE_M * 60.0 / 1000.0;

    // ---- OEM-LIKE FILTER ----
    if (speed_kmh > displaySpeed)
    {
      displaySpeed = speed_kmh;
    }
    else
    {
      displaySpeed = displaySpeed * 0.85
                   + speed_kmh * 0.15;
    }

    // ---- HARD ZERO LOCK ----
    if (pulsesPerSec < 1)
    {
      displaySpeed *= 0.6;

      if (displaySpeed < 0.2)
      {
        displaySpeed = 0;
      }
    }

    // ---- SERIAL OUTPUT ----
    Serial.print("Pulses/s: ");
    Serial.print((int)pulsesPerSec);

    Serial.print(" | RPM: ");
    Serial.print((int)rpm);

    Serial.print(" | Speed: ");
    Serial.print((int)(displaySpeed + 0.5));

    Serial.println(" km/h");

    lastSampleTime = now;
  }
}
