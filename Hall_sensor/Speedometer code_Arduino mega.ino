// =====================================================
// HUB MOTOR SPEEDOMETER - FINAL CALIBRATED VERSION
// =====================================================

// ---------------- USER CALIBRATION ----------------
#define SPEED_PIN 2                  // White speed signal wire
#define PULSES_PER_REV 30             // Calibrated to OEM speedometer
#define WHEEL_CIRCUMFERENCE_M 1.256   // 40 cm radius wheel

// ---------------- TIMING ----------------
#define SAMPLE_INTERVAL 200           // ms (fast + stable)

// ---------------- GLOBALS ----------------
volatile uint32_t pulseCount = 0;

uint32_t lastSampleTime = 0;

float rpm = 0.0;
float speed_kmh = 0.0;
float displaySpeed = 0.0;

// ---------------- INTERRUPT ----------------
void pulseISR() {
  pulseCount++;
}

void setup() {
  Serial.begin(115200);

  pinMode(SPEED_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(SPEED_PIN), pulseISR, RISING);

  Serial.println("=== HUB MOTOR SPEEDOMETER READY ===");
}

void loop() {
  uint32_t now = millis();

  if (now - lastSampleTime >= SAMPLE_INTERVAL) {

    // ---- SAFE READ ----
    noInterrupts();
    uint32_t pulses = pulseCount;
    pulseCount = 0;
    interrupts();

    // ---- SCALE TO PULSES / SECOND ----
    float pulsesPerSec = pulses * (1000.0 / SAMPLE_INTERVAL);

    // ---- RPM ----
    rpm = (pulsesPerSec / PULSES_PER_REV) * 60.0;

    // ---- SPEED km/h ----
    speed_kmh = rpm * WHEEL_CIRCUMFERENCE_M * 60.0 / 1000.0;

    // ---- OEM-LIKE FILTER ----
    if (speed_kmh > displaySpeed) {
      displaySpeed = speed_kmh;                 // instant rise
    } else {
      displaySpeed = displaySpeed * 0.85        // smooth fall
                   + speed_kmh * 0.15;
    }

    // ---- HARD ZERO LOCK ----
    if (pulsesPerSec < 1) {
      displaySpeed *= 0.6;
      if (displaySpeed < 0.2) displaySpeed = 0;
    }

    // ---- OUTPUT ----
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