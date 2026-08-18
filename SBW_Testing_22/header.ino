#ifndef SBW_H
#define SBW_H

#include <Arduino.h>
#include <HardwareTimer.h>

//=======================LEGEND=======================//
//Motor No. | Name               | Timer | Wheel    | Encoder | PWM Timer
//Motor 1   | Nema 23            |  2    | Steering |   A     | TIM1
//Motor 2   | Nema 34 (Green)    |  3    | Front    |   B     | TIM4
//Motor 3   | Nema 34 (Blue)     |  5    | Rear     |   C     | TIM8
//=======================LEGEND=======================//

// ================= SERIAL =================
#define SERIAL_BAUD 115200
#define COMMAND_TIMEOUT 100
#define MAX_COMMAND_LENGTH 32

// ================= GLOBAL VARS =================
String inputBuffer = "";
unsigned long lastCommandTime = 0;
bool ledState = false;
bool commandInProgress = false;
bool invertMotorC = false;
bool systemEnable = true;   // true = normal, false = zero mode


long encA = 0;
long encB = 0;
long encC = 0;

// ============ CLOSED LOOP - MEASURED ON YOUR RIG ============
// All three encoders are 4000 counts/rev.
// A = -13500 (3.375 rev) gave B = +4000 and C = -4000 (1 rev each).
// So the wheel turns 4000/13500 = 0.2963 rev per steering rev.
//
// ANY motor can be the master. sysPos is always kept in STEERING counts:
//   A master -> sysPos = posA
//   B master -> sysPos = posB / (RATIO * SIGN_B)     <-- divide by 0.2963
//   C master -> sysPos = posC / (RATIO * SIGN_C)

float RATIO = 0.2963f;   // wheel revs per steering rev - RAISE for sharper steering

int SIGN_B = -1;         // A counts DOWN while B counts UP
int SIGN_C = +1;         // A counts DOWN while C counts DOWN

// Which way each encoder moves for a POSITIVE step command on that motor.
// B and C are confirmed. If motor A RUNS AWAY instead of following, flip A.
int STEP_SIGN_A = +1;
int STEP_SIGN_B = -1;
int STEP_SIGN_C = +1;

float GAIN     = 1.0f;   // lower if it oscillates, raise if it crawls

long  TOL      = 20;     // counts - close enough for the WHEELS (~1.8 deg)
long  TOL_A    = 67;     // steering needs 3.375x the counts, so 3.375x the tolerance

long  MAX_STEP   = 80;   // biggest wheel correction per loop pass
long  MAX_STEP_A = 200;  // steering moves 3.375x further, so it needs more

// How much a motor must move ON ITS OWN before it is treated as the master.
// Raise it if a slave grabs mastership by itself, lower it if hand-turning
// a wheel is ignored.
const long MASTER_DEADBAND = 8;

// true positions, counted from the encoders every pass
long posA = 0, posB = 0, posC = 0;
long lastRawA = 0, lastRawB = 0, lastRawC = 0;

// where each motor SHOULD be, in its own encoder counts
long targetA = 0, targetB = 0, targetC = 0;

// the one shared position, always in STEERING counts
float sysPos = 0;

// what we commanded last pass - a motor that moved with a ZERO command
// is one somebody turned by hand
long lastCmdA = 0, lastCmdB = 0, lastCmdC = 0;

// ================= MOTOR PINS =================
// Motor 1
#define PUL1_PIN PC0
#define DIR1_PIN PC1
#define ENA1_PIN PC8

// Motor 2
#define PUL2_PIN PA11
#define DIR2_PIN PC5
#define ENA2_PIN PA8

// Motor 3
#define PUL3_PIN PC6
#define DIR3_PIN PB3
#define ENA3_PIN PB5

// ================= TIMERS =================
TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim5;

long currA, currB, currC;

// ================= CONSTANTS =================
const unsigned long TIMEOUT_MS = 500;
const int PWM_PERIOD_US = 200;

// ================= STATE =================
enum State { IDLE, FOLLOWING_A, FOLLOWING_B, FOLLOWING_C };
State currentState = IDLE;

long prevA = 0, prevB = 0, prevC = 0;
unsigned long lastChangeTime = 0;

// ================= FUNCTION DECLARATIONS =================
void TIM1_PWM_Init();
void TIM4_PWM_Init();
void TIM8_PWM_Init();

void driveMotor(char motor, long steps);
void driveMotorsSimultaneously(char m1, char m2, long s1, long s2);
void allEnablesHigh();

bool DRIVE_A = false;    // steering is a hand input, not an actuator

// ================= FUNCTION DEFINITIONS =================
void maininit(){
  // Initialize timing
  lastCommandTime = millis();

  pinMode(DIR1_PIN, OUTPUT); pinMode(ENA1_PIN, OUTPUT);
  pinMode(DIR2_PIN, OUTPUT); pinMode(ENA2_PIN, OUTPUT);
  pinMode(DIR3_PIN, OUTPUT); pinMode(ENA3_PIN, OUTPUT);

  allEnablesHigh();

  TIM1_PWM_Init();
  TIM4_PWM_Init();
  TIM8_PWM_Init();

  // ---- KEEP YOUR ORIGINAL ENCODER INIT CODE HERE ----
  //===== End of Motor pins setup ==========

  // ==== TIM2 Encoder (NEMA23) ====
   TIM_Encoder_InitTypeDef sConfig2 = {0};
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig2.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig2.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig2.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig2.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig2.IC1Filter = 0;
  sConfig2.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig2.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig2.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig2.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig2) != HAL_OK) {
    Serial.println("Error: TIM2 Encoder Init Failed!");
    while(1);
  }

  // ==== TIM3 Encoder (Nema 34 - Green - Front) ====
  TIM_Encoder_InitTypeDef sConfig3 = {0};
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig3.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig3.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig3.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig3.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig3.IC1Filter = 0;
  sConfig3.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig3.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig3.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig3.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig3) != HAL_OK) {
    Serial.println("Error: TIM3 Encoder Init Failed!");
    while(1);
  }

   // ==== TIM5 Encoder (Nema 34 - Blue - Rear) ====
  TIM_Encoder_InitTypeDef sConfig5 = {0};
  htim5.Instance = TIM5;
  htim5.Init.Prescaler = 0;
  htim5.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim5.Init.Period = 4294967295;
  htim5.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim5.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig5.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig5.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig5.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig5.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig5.IC1Filter = 0;
  sConfig5.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig5.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig5.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig5.IC2Filter = 0;
  if (HAL_TIM_Encoder_Init(&htim5, &sConfig5) != HAL_OK) {
    Serial.println("Error: TIM5 Encoder Init Failed!");
    while(1);
  }
  
  // Start all three encoders
  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK) {
    Serial.println("Error: TIM2 Encoder Start Failed!");
    while(1);
  }
  if (HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK) {
    Serial.println("Error: TIM3 Encoder Start Failed!");
    while(1);
  }
  if (HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL) != HAL_OK) {
    Serial.println("Error: TIM5 Encoder Start Failed!");
    while(1);
  }

  // zero everything - park BOTH road wheels at centre before power-up
  __HAL_TIM_SET_COUNTER(&htim2, 0);
  __HAL_TIM_SET_COUNTER(&htim3, 0);
  __HAL_TIM_SET_COUNTER(&htim5, 0);
  lastRawA = lastRawB = lastRawC = 0;
  posA = posB = posC = 0;
  targetA = targetB = targetC = 0;
  sysPos = 0;
  lastCmdA = lastCmdB = lastCmdC = 0;
  currentState = IDLE;

  // Reset encoders if needed
  encA = 0;
  encB = 0;
  encC = 0;
}

// ---------- ENABLES ----------
void allEnablesHigh() {
  digitalWrite(ENA1_PIN, HIGH);
  digitalWrite(ENA2_PIN, HIGH);
  digitalWrite(ENA3_PIN, HIGH);
}

// ================= CLOSED LOOP - ANY MOTOR CAN BE MASTER =================
void enable(long cA,long cB,long cC) {

  // ---- 1. TRUE POSITIONS - read every pass, never discarded ----
  long dA = cA - lastRawA;  posA += dA;  lastRawA = cA;

  long dB = cB - lastRawB;              // TIM3 is 16-bit, unwrap it
  if (dB >  32767) dB -= 65536;
  if (dB < -32767) dB += 65536;
  posB += dB;  lastRawB = cB;

  long dC = cC - lastRawC;  posC += dC;  lastRawC = cC;

  // ---- 2. WHO IS THE MASTER? ----
  // A motor only qualifies if it MOVED while we did NOT command it,
  // which means a hand turned it.
  bool freeA = (lastCmdA == 0) && (labs(dA) > MASTER_DEADBAND);
  bool freeB = (lastCmdB == 0) && (labs(dB) > MASTER_DEADBAND);
  bool freeC = (lastCmdC == 0) && (labs(dC) > MASTER_DEADBAND);

  if (currentState == IDLE) {
    if (freeA || freeB || freeC) {
      long mA = freeA ? labs(dA) : 0;
      long mB = freeB ? labs(dB) : 0;
      long mC = freeC ? labs(dC) : 0;

      if      (mA >= mB && mA >= mC) currentState = FOLLOWING_A;
      else if (mB >= mC)             currentState = FOLLOWING_B;
      else                           currentState = FOLLOWING_C;

      lastChangeTime = millis();
    }
  } else {
    // ONLY the master keeps itself alive. A slave being corrected must
    // never refresh this, or the master can never be handed over.
    if ((currentState == FOLLOWING_A && labs(dA) > MASTER_DEADBAND) ||
        (currentState == FOLLOWING_B && labs(dB) > MASTER_DEADBAND) ||
        (currentState == FOLLOWING_C && labs(dC) > MASTER_DEADBAND)) {
      lastChangeTime = millis();
    }
  }

  // ---- 3. ONE SHARED POSITION, ALWAYS IN STEERING COUNTS ----
  // Only the master writes it. In IDLE it is frozen, so nothing jumps.
  if      (currentState == FOLLOWING_A) sysPos = (float)posA;
  else if (currentState == FOLLOWING_B) sysPos = (float)posB / (RATIO * (float)SIGN_B);
  else if (currentState == FOLLOWING_C) sysPos = (float)posC / (RATIO * (float)SIGN_C);

  targetA = (long)(sysPos);
  targetB = (long)(sysPos * RATIO * (float)SIGN_B);
  targetC = (long)(sysPos * RATIO * (float)SIGN_C);

  // ---- 4. ERROR -> CORRECTION ----
  // The master is never driven - it IS the input.
  long errA = targetA - posA;
  long errB = targetB - posB;
  long errC = targetC - posC;

  long cmdA = 0, cmdB = 0, cmdC = 0;

  if (DRIVE_A && currentState != FOLLOWING_A && labs(errA) > TOL_A) {
    cmdA = (long)((float)errA * GAIN * (float)STEP_SIGN_A);
    if (cmdA >  MAX_STEP_A) cmdA =  MAX_STEP_A;
    if (cmdA < -MAX_STEP_A) cmdA = -MAX_STEP_A;
  }

  if (currentState != FOLLOWING_B && labs(errB) > TOL) {
    cmdB = (long)((float)errB * GAIN * (float)STEP_SIGN_B);
    if (cmdB >  MAX_STEP) cmdB =  MAX_STEP;
    if (cmdB < -MAX_STEP) cmdB = -MAX_STEP;
  }

  if (currentState != FOLLOWING_C && labs(errC) > TOL) {
    cmdC = (long)((float)errC * GAIN * (float)STEP_SIGN_C);
    if (cmdC >  MAX_STEP) cmdC =  MAX_STEP;
    if (cmdC < -MAX_STEP) cmdC = -MAX_STEP;
  }

  // ---- 5. ENABLES - a motor is held ONLY while it is being corrected ----
  // Everything else is released, so any shaft can be turned by hand.
  digitalWrite(ENA1_PIN, (cmdA != 0) ? LOW : HIGH);
  digitalWrite(ENA2_PIN, (cmdB != 0) ? LOW : HIGH);
  digitalWrite(ENA3_PIN, (cmdC != 0) ? LOW : HIGH);

  if (cmdA != 0 || cmdB != 0 || cmdC != 0) {
    delayMicroseconds(50);            // let the driver wake before pulsing
  }

  // ---- 6. DRIVE ----
  if (cmdB != 0 || cmdC != 0) driveMotorsSimultaneously('B', 'C', cmdB, cmdC);
  if (cmdA != 0)              driveMotor('A', cmdA);

  // ---- 7. RELEASE THE MASTER WHEN IT GOES STILL ----
  if (currentState != IDLE && (millis() - lastChangeTime > TIMEOUT_MS)) {
    currentState = IDLE;
  }

  lastCmdA = cmdA;
  lastCmdB = cmdB;
  lastCmdC = cmdC;
}

// ---------- MOTOR DRIVE ----------
void driveMotor(char motor, long steps) {
  if (steps == 0) return;

  TIM_HandleTypeDef* htim;
  int dirPin;

  if (motor == 'A') { htim = &htim1; dirPin = DIR1_PIN; }
  else if (motor == 'B') { htim = &htim4; dirPin = DIR2_PIN; }
  else { htim = &htim8; dirPin = DIR3_PIN; }

  digitalWrite(dirPin, (steps > 0) ? HIGH : LOW);
  long absSteps = labs(steps);

  HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
  uint32_t start = micros();
  uint32_t runUs = (uint32_t)absSteps * PWM_PERIOD_US;
  while ((micros() - start) < runUs) { }
  HAL_TIM_PWM_Stop(htim, TIM_CHANNEL_1);
}

// Drive two motors simultaneously using PWM timers
void driveMotorsSimultaneously(char motor1, char motor2, long steps1, long steps2) {
  if (steps1 == 0 && steps2 == 0) return;
  
  TIM_HandleTypeDef* htim1_sel;
  TIM_HandleTypeDef* htim2_sel;
  int dirPin1, dirPin2;
  
  // Assign motor1
  if (motor1 == 'A') {
    htim1_sel = &htim1;
    dirPin1 = DIR1_PIN;
  } else if (motor1 == 'B') {
    htim1_sel = &htim4;
    dirPin1 = DIR2_PIN;
  } else {
    htim1_sel = &htim8;
    dirPin1 = DIR3_PIN;
  }
  
  // Assign motor2
  if (motor2 == 'A') {
    htim2_sel = &htim1;
    dirPin2 = DIR1_PIN;
  } else if (motor2 == 'B') {
    htim2_sel = &htim4;
    dirPin2 = DIR2_PIN;
  } else {
    htim2_sel = &htim8;
    dirPin2 = DIR3_PIN;
  }
  
  long absSteps1 = labs(steps1);
  long absSteps2 = labs(steps2);

  // Set direction only for the motor that is actually moving
  if (absSteps1 > 0) digitalWrite(dirPin1, (steps1 > 0) ? HIGH : LOW);
  if (absSteps2 > 0) digitalWrite(dirPin2, (steps2 > 0) ? HIGH : LOW);

  // Each motor stops at ITS OWN step count.
  // steps = 0 means that motor gets NO pulses at all.
  uint32_t us1 = (uint32_t)absSteps1 * PWM_PERIOD_US;
  uint32_t us2 = (uint32_t)absSteps2 * PWM_PERIOD_US;
  uint32_t usMax = (us1 > us2) ? us1 : us2;

  bool run1 = (absSteps1 > 0);
  bool run2 = (absSteps2 > 0);

  if (run1) HAL_TIM_PWM_Start(htim1_sel, TIM_CHANNEL_1);
  if (run2) HAL_TIM_PWM_Start(htim2_sel, TIM_CHANNEL_1);

  uint32_t start = micros();
  while ((micros() - start) < usMax) {
    uint32_t el = micros() - start;
    if (run1 && el >= us1) { HAL_TIM_PWM_Stop(htim1_sel, TIM_CHANNEL_1); run1 = false; }
    if (run2 && el >= us2) { HAL_TIM_PWM_Stop(htim2_sel, TIM_CHANNEL_1); run2 = false; }
  }

  if (run1) HAL_TIM_PWM_Stop(htim1_sel, TIM_CHANNEL_1);
  if (run2) HAL_TIM_PWM_Stop(htim2_sel, TIM_CHANNEL_1);
}

// ---------- PWM INIT ----------
// PWM Timer Init Functions (exact pin mapping to your PUL pins)
void TIM1_PWM_Init() {
  __HAL_RCC_TIM1_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_0;  // PC0 = PUL1_PIN
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM1;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  
  HAL_TIM_PWM_Init(&htim1);

  TIM_OC_InitTypeDef sConfigOC = {0};
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = (htim1.Init.Period + 1) / 2;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);
}

void TIM4_PWM_Init() {
  __HAL_RCC_TIM4_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_11; // PA11 = PUL2_PIN
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF10_TIM4;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  
  HAL_TIM_PWM_Init(&htim4);

  TIM_OC_InitTypeDef sConfigOC = {0};
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = (htim4.Init.Period + 1) / 2;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_1);
}

void TIM8_PWM_Init() {
  __HAL_RCC_TIM8_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = GPIO_PIN_6;  // PC6 = PUL3_PIN
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_TIM8;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  
  HAL_TIM_PWM_Init(&htim8);

  TIM_OC_InitTypeDef sConfigOC = {0};
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = (htim8.Init.Period + 1) / 2;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1);
}

//==== Timer selection for encoder reading ================//

// ==== MSP Init for Encoder Pins ====
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef* htim_encoder)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(htim_encoder->Instance==TIM2)
  {
    /* Peripheral clock enable */
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM2 GPIO Configuration
    PA1     ------> TIM2_CH2
    PA15     ------> TIM2_CH1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_1|GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if(htim_encoder->Instance==TIM3)
  {
    /* Peripheral clock enable */
    __HAL_RCC_TIM3_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM3 GPIO Configuration
    PA4     ------> TIM3_CH2
    PA6     ------> TIM3_CH1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_4|GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if(htim_encoder->Instance==TIM5)
  {
    /* Peripheral clock enable */
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**TIM5 GPIO Configuration
    PA0     ------> TIM5_CH1
    PC12     ------> TIM5_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM5;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = GPIO_PIN_12;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM5;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);
  }
}


#endif