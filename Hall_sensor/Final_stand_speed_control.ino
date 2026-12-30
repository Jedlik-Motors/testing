// =====================================================
// SPEEDOMETER + STAND CONTROL (NO INTERRUPTS VERSION)
// FINAL STABLE ECU STYLE
// =====================================================

#define SPEED_PIN 2
#define PULSES_PER_REV 30
#define WHEEL_CIRCUMFERENCE_M 1.256
#define SAMPLE_INTERVAL 200

#define PUL1 5
#define DIR1 6
#define ENA1 7
#define PUL2 8
#define DIR2 9
#define ENA2 10

#define STEP_DELAY 500
#define STEPS_EXTEND 1200

#define SPEED_EXTEND 6.0
#define SPEED_RETRACT 4.0

uint32_t pulseCount = 0;
uint32_t lastSampleTime = 0;

bool motorsExtended = false;
bool lastSensorState = HIGH;
unsigned long lastEdgeTime = 0;

float rpm = 0;
float speed_kmh = 0;
float displaySpeed = 0;


// ---------------- MOTOR ----------------
void stepBothMotorsInit(int steps, bool dir1, bool dir2) {

  digitalWrite(DIR1, dir1);
  digitalWrite(DIR2, dir2);

  for (int i = 0; i < steps; i++) {

    // pulse both motors HIGH together
    digitalWrite(PUL1, HIGH);
    digitalWrite(PUL2, HIGH);
    delayMicroseconds(STEP_DELAY);

    // pulse both motors LOW together
    digitalWrite(PUL1, LOW);
    digitalWrite(PUL2, LOW);
    delayMicroseconds(STEP_DELAY);
  }
}



void stepBothMotors(int steps, bool dir1, bool dir2) {

  digitalWrite(DIR1, dir1);
  digitalWrite(DIR2, dir2);

  for (int i = 0; i < steps; i++) {

    // pulse both motors HIGH together
    digitalWrite(PUL1, HIGH);
    digitalWrite(PUL2, HIGH);
    delayMicroseconds(STEP_DELAY);

    // pulse both motors LOW together
    digitalWrite(PUL1, LOW);
    digitalWrite(PUL2, LOW);
    delayMicroseconds(STEP_DELAY);
  }
}


void extendMotors(){
  //enableMotors(true);

  // Motor1 forward, Motor2 reverse
  stepBothMotors(STEPS_EXTEND, LOW, HIGH);

  motorsExtended=true;
  Serial.println("MOTORS EXTENDED");
}


void retractMotors(){
  //enableMotors(true);

  // Reverse directions
  stepBothMotors(STEPS_EXTEND, HIGH, LOW);

  motorsExtended=false;
  //enableMotors(false);
  Serial.println("MOTORS RETRACTED");
}



// ---------------- SETUP ----------------
void setup(){
  Serial.begin(115200);
  pinMode(SPEED_PIN,INPUT_PULLUP);

  pinMode(PUL1,OUTPUT); pinMode(DIR1,OUTPUT); pinMode(ENA1,OUTPUT);
  pinMode(PUL2,OUTPUT); pinMode(DIR2,OUTPUT); pinMode(ENA2,OUTPUT);
  digitalWrite(ENA1,LOW);
  digitalWrite(ENA2,LOW);

  //enableMotors(false);

  Serial.println("=== SPEEDOMETER READY ===");
  stepBothMotorsInit(100, HIGH, LOW);
}


// ---------------- LOOP ----------------
void loop(){

  // ---- CLEAN EDGE DETECTION ----
  bool sensorState = digitalRead(SPEED_PIN);

  if(sensorState != lastSensorState){
    unsigned long now = millis();

    // Ignore bounce faster than 5ms
    if(now - lastEdgeTime > 5){
      if(sensorState == LOW){   // count only falling edge
        pulseCount++;
      }
      lastEdgeTime = now;
    }

    lastSensorState = sensorState;
  }


  // ---- SAMPLE SPEED ----
  uint32_t now = millis();

  if(now - lastSampleTime >= SAMPLE_INTERVAL){

    uint32_t pulses = pulseCount;
    pulseCount = 0;

    // Ignore very small counts
    if(pulses < 2) pulses = 0;

    float pulsesPerSec = pulses * (1000.0/SAMPLE_INTERVAL);
    rpm = (pulsesPerSec/PULSES_PER_REV)*60.0;
    speed_kmh = rpm*WHEEL_CIRCUMFERENCE_M*60.0/1000.0;

    if(speed_kmh < 3) speed_kmh = 0;
    if(speed_kmh > 120) speed_kmh = displaySpeed;

    // smoothing
    displaySpeed = displaySpeed*0.85 + speed_kmh*0.15;

    // motor control
    if(displaySpeed > SPEED_EXTEND && !motorsExtended){
      extendMotors();
    }
    else if(displaySpeed < SPEED_RETRACT && motorsExtended){
      retractMotors();
    }

    Serial.print("Speed: ");
    Serial.print((int)(displaySpeed+0.5));
    Serial.print(" km/h | Motors: ");
    Serial.println(motorsExtended?"EXTENDED":"RETRACTED");

    lastSampleTime = now;
  }
}
