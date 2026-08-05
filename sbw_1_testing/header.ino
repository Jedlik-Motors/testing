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

// ================= TRAVEL POSITIONS =================
// Each motor uses only its own raw encoder position for its limit.
long posA = 0;
long posB = 0;
long posC = 0;

// ================= TRAVEL LIMITS =================
// PLACEHOLDERS: replace with measured safe raw encoder limits before
// powered travel testing. Motor B limits must stay within int16_t range.
#define MOTOR_A_MIN            -1000
#define MOTOR_A_MAX             1000
#define MOTOR_B_MIN            -2000
#define MOTOR_B_MAX             2000
#define MOTOR_C_MIN            -1000
#define MOTOR_C_MAX             1000
#define WHEEL_TO_STEER_RATIO     5.0f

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

// ================================================================
//  FRONT MOTOR LIMIT TEST
//  Motor B's limit is enforced using ONLY posB. The leader's command
//  is the movement request; we learn the sign relationship between
//  the command and B's actual encoder change, then block only motion
//  that would push posB past its own min/max. Motion away from a
//  reached boundary is always allowed.
// ================================================================
long lastPosB = 0;
long lastCmdB = 0;
int cmdToEncSignB = 0;   // +1 = same sign, -1 = inverted, 0 = not yet learned
bool bCalibrated = false;
// Minimum encoder movement (in counts) before we trust calibration.
// Below this, we assume the encoder is just sitting on noise and ignore it.
// Shared between the front (B) and rear (C) limit tests — both use 20.
const long CAL_MIN_DX = 20;
// Edge-triggered limit reporting for Motor B (front). We only print the
// LIMIT message once, on the loop where the limit first engages.
// Otherwise the serial port floods and starves the loop, which is what
// causes the fast-rotation overshoot.
bool wasAtLimitB = false;

// ---- Motor C (rear) limit state — mirrors the Motor B state above. ----
long lastPosC = 0;
long lastCmdC = 0;
int cmdToEncSignC = 0;   // +1 = same sign, -1 = inverted, 0 = not yet learned
bool cCalibrated = false;
bool wasAtLimitC = false;

long limitFrontMotor(long stepsFromA)
{
  if (stepsFromA == 0) return 0;

  // ---- learn sign relationship from the previous command's effect ----
  long dB = posB - lastPosB;
  // Only calibrate when we see REAL movement, not encoder noise.
  if (!bCalibrated && lastCmdB != 0 && abs(dB) >= CAL_MIN_DX) {
    bool cmdPositive = (lastCmdB > 0);
    bool encPositive = (dB > 0);
    cmdToEncSignB = (cmdPositive == encPositive) ? 1 : -1;
    bCalibrated = true;
  }
  // If we sent a command but the encoder hasn't moved yet, keep lastCmdB
  // so the NEXT call can calibrate once motion is observed.
  if (!bCalibrated) {
    if (lastCmdB != 0 && abs(dB) < CAL_MIN_DX) {
      return stepsFromA;
    }
    lastPosB = posB;
    lastCmdB = stepsFromA;
    return stepsFromA;
  }
  lastPosB = posB;
  lastCmdB = stepsFromA;

  // ---- predict which way posB will move for this command ----
  // predictedEncoderSign = sign of the encoder delta we expect.
  // If cmdToEncSignB == -1 (inverted wiring), a positive command moves
  // posB negative.
  int predictedEncoderSign = (stepsFromA > 0) ? cmdToEncSignB : -cmdToEncSignB;

  // ---- clamp the command to the remaining safe distance to the boundary ----
  // Without this, a single large command (e.g. cmd=2160) can blast posB
  // past the limit in one burst, because the limit check only runs once
  // per loop. Trim the command so posB will land at the boundary, not past it.
  long allowed = stepsFromA;
  bool blockedHere = false;
  long headroom;
  if (predictedEncoderSign > 0) {
    headroom = MOTOR_B_MAX - posB;          // >0 means we have room to climb
    if (headroom <= 0) {
      blockedHere = true;
      allowed = 0;
    } else if (allowed > headroom) allowed = headroom;
  } else if (predictedEncoderSign < 0) {
    headroom = posB - MOTOR_B_MIN;          // >0 means we have room to descend
    if (headroom <= 0) {
      blockedHere = true;
      allowed = 0;
    } else if (-allowed > headroom) allowed = -headroom;
  }

  // Edge-triggered report: only print on the loop that crosses into the
  // blocked state. While we sit at the limit we stay silent so the loop
  // is not starved by Serial.print (which is what causes the fast-rotation
  // overshoot).
  if (blockedHere && !wasAtLimitB) {
    Serial.print("FRONT LIMIT posB=");
    Serial.print(posB);
    Serial.print(" cmd=");
    Serial.print(stepsFromA);
    Serial.print(" dB=");
    Serial.println(dB);
  }
  wasAtLimitB = blockedHere;

  return allowed;
}

// ================================================================
//  REAR MOTOR LIMIT TEST
//  Same shape as limitFrontMotor(), but for Motor C (TIM5, rear).
//  posC is clamped against MOTOR_C_MIN / MOTOR_C_MAX; the sign
//  relationship between the command and the encoder is auto-learned
//  on the first real motion. Edge-triggered reporting keeps the
//  serial port from flooding the loop.
// ================================================================
long limitRearMotor(long stepsFromLeader)
{
  if (stepsFromLeader == 0) return 0;

  // ---- learn sign relationship from the previous command's effect ----
  long dC = posC - lastPosC;
  if (!cCalibrated && lastCmdC != 0 && abs(dC) >= CAL_MIN_DX) {
    bool cmdPositive = (lastCmdC > 0);
    bool encPositive = (dC > 0);
    cmdToEncSignC = (cmdPositive == encPositive) ? 1 : -1;
    cCalibrated = true;
  }
  // If we sent a command but the encoder hasn't moved yet, keep lastCmdC
  // so the NEXT call can calibrate once motion is observed.
  if (!cCalibrated) {
    if (lastCmdC != 0 && abs(dC) < CAL_MIN_DX) {
      return stepsFromLeader;
    }
    lastPosC = posC;
    lastCmdC = stepsFromLeader;
    return stepsFromLeader;
  }
  lastPosC = posC;
  lastCmdC = stepsFromLeader;

  // ---- predict which way posC will move for this command ----
  int predictedEncoderSign = (stepsFromLeader > 0) ? cmdToEncSignC : -cmdToEncSignC;

  // ---- clamp the command to the remaining safe distance to the boundary ----
  long allowed = stepsFromLeader;
  bool blockedHere = false;
  long headroom;
  if (predictedEncoderSign > 0) {
    headroom = MOTOR_C_MAX - posC;          // >0 means we have room to climb
    if (headroom <= 0) {
      blockedHere = true;
      allowed = 0;
    } else if (allowed > headroom) allowed = headroom;
  } else if (predictedEncoderSign < 0) {
    headroom = posC - MOTOR_C_MIN;          // >0 means we have room to descend
    if (headroom <= 0) {
      blockedHere = true;
      allowed = 0;
    } else if (-allowed > headroom) allowed = -headroom;
  }

  // Edge-triggered report: only print on the loop that crosses into the
  // blocked state. While we sit at the limit we stay silent so the loop
  // is not starved by Serial.print.
  if (blockedHere && !wasAtLimitC) {
    Serial.print("REAR LIMIT posC=");
    Serial.print(posC);
    Serial.print(" cmd=");
    Serial.print(stepsFromLeader);
    Serial.print(" dC=");
    Serial.println(dC);
  }
  wasAtLimitC = blockedHere;

  return allowed;
}

// ================================================================
//  MASTER / FOLLOWER
// ================================================================
void enable(long cA, long cB, long cC) {

  long deltaA = cA - prevA;
  long deltaB = cB - prevB;
  long deltaC = cC - prevC;

  prevA = cA;
  prevB = cB;
  prevC = cC;

  // ---- each position is its own raw encoder reading ----
  posA = cA;
  posB = cB;
  posC = cC;

  // ---- deadband ----
  const long ENC_DEADBAND = 5;
  if (abs(deltaA) < ENC_DEADBAND) deltaA = 0;
  if (abs(deltaB) < ENC_DEADBAND) deltaB = 0;
  if (abs(deltaC) < ENC_DEADBAND) deltaC = 0;

  long absDeltaA = abs(deltaA);
  long absDeltaB = abs(deltaB);
  long absDeltaC = abs(deltaC);

  bool hasMovement = (deltaA != 0 || deltaB != 0 || deltaC != 0);

  // ---- pick the master ----
  if (currentState == IDLE) {
    if (!hasMovement) return;

    long maxDelta = max(max(absDeltaA, absDeltaB), absDeltaC);

    if (maxDelta == absDeltaA) {
      currentState = FOLLOWING_A;
      digitalWrite(ENA2_PIN, LOW);
      digitalWrite(ENA3_PIN, LOW);
    } else if (maxDelta == absDeltaB) {
      currentState = FOLLOWING_B;
      digitalWrite(ENA1_PIN, LOW);
      digitalWrite(ENA3_PIN, LOW);
    } else {
      currentState = FOLLOWING_C;
      digitalWrite(ENA1_PIN, LOW);
      digitalWrite(ENA2_PIN, LOW);
    }
    lastChangeTime = millis();
  }

  // ================= STEERING IS MASTER =================
  // Test Motors B (front) and C (rear) together: deltaA commands step
  // pulses on PA11 (Motor B) and PC6 (Motor C). Each motor's own
  // encoder enforces its own limit via limitFrontMotor / limitRearMotor.
  if (currentState == FOLLOWING_A) {
    if (deltaA != 0) {
      long wheelSteps = (long)(deltaA * WHEEL_TO_STEER_RATIO);
      long stepsB = limitFrontMotor(wheelSteps);
      long stepsC = limitRearMotor(wheelSteps);

      // driveMotor() returns early on 0, so the deadband clamp from each
      // limit test naturally suppresses idle PWM ticks.
      if (stepsB != 0) driveMotor('B', stepsB);
      if (stepsC != 0) driveMotor('C', stepsC);
      lastChangeTime = millis();
    }
  }

  // Other leader modes are disabled during the limit test.

  // ---- timeout ----
  if (currentState != IDLE && (millis() - lastChangeTime > TIMEOUT_MS)) {
    allEnablesHigh();
    currentState = IDLE;
  }

  // ---- command timeout ----
  if (commandInProgress && (millis() - lastCommandTime) > COMMAND_TIMEOUT) {
    commandInProgress = false;
    inputBuffer = "";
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

  // Set direction only for motors that will move.
  if (steps1 != 0) digitalWrite(dirPin1, (steps1 > 0) ? HIGH : LOW);
  if (steps2 != 0) digitalWrite(dirPin2, (steps2 > 0) ? HIGH : LOW);

  long absSteps1 = abs(steps1);
  long absSteps2 = abs(steps2);
  long maxSteps = max(absSteps1, absSteps2);
  bool running1 = (absSteps1 > 0);
  bool running2 = (absSteps2 > 0);

  // A follower clamped to zero must never receive PWM pulses.
  if (running1) HAL_TIM_PWM_Start(htim1_sel, TIM_CHANNEL_1);
  if (running2) HAL_TIM_PWM_Start(htim2_sel, TIM_CHANNEL_1);

  for (long i = 0; i < maxSteps; i++) {
    delayMicroseconds(PWM_PERIOD_US);

    if (running1 && i + 1 >= absSteps1) {
      HAL_TIM_PWM_Stop(htim1_sel, TIM_CHANNEL_1);
      running1 = false;
    }
    if (running2 && i + 1 >= absSteps2) {
      HAL_TIM_PWM_Stop(htim2_sel, TIM_CHANNEL_1);
      running2 = false;
    }
  }

  // Safety stop in case a timer was not stopped inside the loop.
  if (running1) HAL_TIM_PWM_Stop(htim1_sel, TIM_CHANNEL_1);
  if (running2) HAL_TIM_PWM_Stop(htim2_sel, TIM_CHANNEL_1);
}

// ---------- PWM INIT ----------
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

// ==== MSP Init for Encoder Pins ====
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef* htim_encoder)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(htim_encoder->Instance==TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**TIM2 GPIO Configuration
    PA1     ------> TIM2_CH2
    PA15    ------> TIM2_CH1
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
    __HAL_RCC_TIM5_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**TIM5 GPIO Configuration
    PA0     ------> TIM5_CH1
    PC12    ------> TIM5_CH2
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