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

// Bidirectional closed-loop extras
long lastPosA = 0, lastPosB = 0, lastPosC = 0;   // for detecting who moved
unsigned long lastMasterChange = 0;
char currentMaster = 'A';                        // 'A', 'B' or 'C'


long encA = 0;
long encB = 0;
long encC = 0;

// ============ CLOSED LOOP - MEASURED ON YOUR RIG ============
// All three encoders are 4000 counts/rev.
// A = 13500 counts (3.375 rev) gave B = +4000 and C = -4000 (1 rev each).
// So the wheel turns 4000/13500 = 0.2963 rev per steering rev.

float RATIO = 0.2963f;   // wheel revs per steering rev - RAISE for sharper steering

int SIGN_B = -1;         // A counts DOWN while B counts UP
int SIGN_C = +1;         // A counts DOWN while C counts DOWN

int STEP_SIGN_B = -1;    // which way posB moves for a POSITIVE step command
int STEP_SIGN_C = +1;

float GAIN     = 1.0f;   // lower if it oscillates, raise if it crawls
long  TOL      = 20;     // counts - close enough, stops hunting (~1.8 deg)
long  MAX_STEP = 80;     // biggest correction burst per loop pass

// true positions, counted from the encoders every pass
long posA = 0, posB = 0, posC = 0;
long lastRawA = 0, lastRawB = 0, lastRawC = 0;

// where each wheel SHOULD be, in its own encoder counts
long targetB = 0, targetC = 0;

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
  targetB = targetC = 0;

  // NEW lines for bidirectional mode
  lastPosA = lastPosB = lastPosC = 0;
  currentMaster = 'A';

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

// ================= CLOSED LOOP =================
void enable(long cA, long cB, long cC) {

  // ---------- 1. Update true positions (same as before) ----------
  long dA = cA - lastRawA;  posA += dA;  lastRawA = cA;

  long dB = cB - lastRawB;
  if (dB >  32767) dB -= 65536;
  if (dB < -32767) dB += 65536;
  posB += dB;  lastRawB = cB;

  long dC = cC - lastRawC;  posC += dC;  lastRawC = cC;

  // ---------- 2. How much each axis moved since last pass ----------
  long moveA = posA - lastPosA;
  long moveB = posB - lastPosB;
  long moveC = posC - lastPosC;
  lastPosA = posA;  lastPosB = posB;  lastPosC = posC;

  // ---------- 3. Compute the three possible target sets ----------
  // A is master
  long tB_fromA = (long)(posA * RATIO * (float)SIGN_B);
  long tC_fromA = (long)(posA * RATIO * (float)SIGN_C);

  // B is master  →  A = B / RATIO ,  C follows A
  long tA_fromB = (long)((float)posB / RATIO * (float)SIGN_B);   // inverse
  long tC_fromB = (long)(tA_fromB * RATIO * (float)SIGN_C);

  // C is master  →  A = C / RATIO ,  B follows A
  long tA_fromC = (long)((float)posC / RATIO * (float)SIGN_C);
  long tB_fromC = (long)(tA_fromC * RATIO * (float)SIGN_B);

  // ---------- 4. Total error for each possible master ----------
  long errA_asMaster = labs(tB_fromA - posB) + labs(tC_fromA - posC);
  long errB_asMaster = labs(tA_fromB - posA) + labs(tC_fromB - posC);
  long errC_asMaster = labs(tA_fromC - posA) + labs(tB_fromC - posB);

  // ---------- 5. Choose the best master ----------
  // Prefer the axis that moved the most recently (you are turning it)
  // Fall back to the one with smallest total error
  char bestMaster = currentMaster;
  long bestErr = 0x7FFFFFFF;

  // Bias toward the axis that actually moved
  if (labs(moveA) > labs(moveB) && labs(moveA) > labs(moveC) && labs(moveA) > 5) {
    bestMaster = 'A';
    bestErr = errA_asMaster;
  } else if (labs(moveB) > labs(moveA) && labs(moveB) > labs(moveC) && labs(moveB) > 5) {
    bestMaster = 'B';
    bestErr = errB_asMaster;
  } else if (labs(moveC) > labs(moveA) && labs(moveC) > labs(moveB) && labs(moveC) > 5) {
    bestMaster = 'C';
    bestErr = errC_asMaster;
  } else {
    // Nobody moved much → pick the master with lowest error
    if (errA_asMaster <= errB_asMaster && errA_asMaster <= errC_asMaster) {
      bestMaster = 'A'; bestErr = errA_asMaster;
    } else if (errB_asMaster <= errC_asMaster) {
      bestMaster = 'B'; bestErr = errB_asMaster;
    } else {
      bestMaster = 'C'; bestErr = errC_asMaster;
    }
  }

  // Hysteresis – don’t switch master too often
  if (bestMaster != currentMaster) {
    if (millis() - lastMasterChange > 80) {   // 80 ms debounce
      currentMaster = bestMaster;
      lastMasterChange = millis();
    }
  }

  // ---------- 6. Compute the actual commands according to current master ----------
  long cmdA = 0, cmdB = 0, cmdC = 0;
  long errA = 0, errB = 0, errC = 0;

  if (currentMaster == 'A') {
    errB = tB_fromA - posB;
    errC = tC_fromA - posC;
    // only drive B and C
  }
  else if (currentMaster == 'B') {
    errA = tA_fromB - posA;
    errC = tC_fromB - posC;
    // only drive A and C
  }
  else { // 'C'
    errA = tA_fromC - posA;
    errB = tB_fromC - posB;
    // only drive A and B
  }

  // Apply gain + clamp (same style as your original code)
  auto makeCmd = [&](long err, int stepSign) -> long {
    if (labs(err) <= TOL) return 0;
    long c = (long)((float)err * GAIN * (float)stepSign);
    if (c >  MAX_STEP) c =  MAX_STEP;
    if (c < -MAX_STEP) c = -MAX_STEP;
    return c;
  };

  if (currentMaster != 'A') cmdA = makeCmd(errA, +1);          // steering sign is normally +1
  if (currentMaster != 'B') cmdB = makeCmd(errB, STEP_SIGN_B);
  if (currentMaster != 'C') cmdC = makeCmd(errC, STEP_SIGN_C);

  // ---------- 7. Drive the slaves ----------
  bool anyMove = (cmdA != 0 || cmdB != 0 || cmdC != 0);

  if (anyMove) {
    // Enable only the motors we are going to move
    if (cmdA) digitalWrite(ENA1_PIN, LOW);
    if (cmdB) digitalWrite(ENA2_PIN, LOW);
    if (cmdC) digitalWrite(ENA3_PIN, LOW);

    // Drive whatever combination is needed
    if (cmdA && cmdB && !cmdC)      driveMotorsSimultaneously('A', 'B', cmdA, cmdB);
    else if (cmdA && cmdC && !cmdB) driveMotorsSimultaneously('A', 'C', cmdA, cmdC);
    else if (cmdB && cmdC && !cmdA) driveMotorsSimultaneously('B', 'C', cmdB, cmdC);
    else if (cmdA)                 driveMotor('A', cmdA);
    else if (cmdB)                 driveMotor('B', cmdB);
    else if (cmdC)                 driveMotor('C', cmdC);

    lastChangeTime = millis();
  }

  // ---------- 8. Release enables when everything is settled ----------
  if (labs(errA) <= TOL && labs(errB) <= TOL && labs(errC) <= TOL &&
      (millis() - lastChangeTime > TIMEOUT_MS)) {
    allEnablesHigh();
  }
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
  long absSteps = abs(steps);

  HAL_TIM_PWM_Start(htim, TIM_CHANNEL_1);
  for (long i = 0; i < absSteps; i++) delayMicroseconds(PWM_PERIOD_US);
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
  
  long absSteps1 = abs(steps1);
  long absSteps2 = abs(steps2);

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