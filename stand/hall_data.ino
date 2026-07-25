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

#define STEP_DELAY 600
#define STEPS_EXTEND 2000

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
void enableMotors(bool enable){
  digitalWrite(ENA1, enable ? LOW : HIGH);
  digitalWrite(ENA2, enable ? LOW : HIGH);
}

void stepMotor(int motor,int steps,bool dir){
  int PUL = (motor==1)?PUL1:PUL2;
  int DIR = (motor==1)?DIR1:DIR2;

  digitalWrite(DIR,dir);
  for(int i=0;i<steps;i++){
    digitalWrite(PUL,HIGH);
    delayMicroseconds(STEP_DELAY);
    digitalWrite(PUL,LOW);
    delayMicroseconds(STEP_DELAY);
  }
}

void extendMotors(){
  enableMotors(true);
  stepMotor(1,STEPS_EXTEND,HIGH);
  stepMotor(2,STEPS_EXTEND,HIGH);
  motorsExtended=true;
  Serial.println("MOTORS EXTENDED");
}

void retractMotors(){
  enableMotors(true);
  stepMotor(1,STEPS_EXTEND,LOW);
  stepMotor(2,STEPS_EXTEND,LOW);
  motorsExtended=false;
  enableMotors(false);
  Serial.println("MOTORS RETRACTED");
}


// ---------------- SETUP ----------------
void setup(){
  Serial.begin(115200);
  pinMode(SPEED_PIN,INPUT_PULLUP);

  pinMode(PUL1,OUTPUT); pinMode(DIR1,OUTPUT); pinMode(ENA1,OUTPUT);
  pinMode(PUL2,OUTPUT); pinMode(DIR2,OUTPUT); pinMode(ENA2,OUTPUT);

  enableMotors(false);

  Serial.println("=== SPEEDOMETER READY ===");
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