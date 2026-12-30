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
long posA = 0;
long posB = 0;
long posC = 0;

const long LIMIT_A = 2000;
const long LIMIT_B = 2000;
const long LIMIT_C = 2000;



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

// ================= CONSTANTS =================
const unsigned long TIMEOUT_MS = 500;
const int PWM_PERIOD_US = 200;

// ================= STATE =================
enum State { IDLE, FOLLOWING_A, FOLLOWING_B, FOLLOWING_C };
State currentState = IDLE;

long prevA = 0, prevB = 0, prevC = 0;
unsigned long lastChangeTime = 0;
long currA, currB, currC;

// ================= FUNCTION DECLARATIONS =================
void TIM1_PWM_Init();
void TIM4_PWM_Init();
void TIM8_PWM_Init();

void driveMotor(char motor, long steps);
void driveMotorsSimultaneously(char m1, char m2, long s1, long s2);
void allEnablesHigh();

// ================= FUNCTION DEFINITIONS =================

void pwminit(){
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

void enable(long cA,long cB,long cC){
  long deltaA = cA - prevA;
  long deltaB = cB - prevB;
  long deltaC = cC - prevC;

// ===== LIMIT LOGIC FOR ALL MOTORS =====

// ---- Motor A ----
  long newA = posA + deltaA;
  if (newA > LIMIT_A) deltaA = LIMIT_A - posA;
  if (newA < -LIMIT_A) deltaA = -LIMIT_A - posA;
  posA += deltaA;

// ---- Motor B ----
  long newB = posB + deltaB;
  if (newB > LIMIT_B) deltaB = LIMIT_B - posB;
  if (newB < -LIMIT_B) deltaB = -LIMIT_B - posB;
  posB += deltaB;

// ---- Motor C ----
  long newC = posC + deltaC;
  if (newC > LIMIT_C) deltaC = LIMIT_C - posC;
  if (newC < -LIMIT_C) deltaC = -LIMIT_C - posC;
  posC += deltaC;


  
  prevA = cA;
  prevB = cB;
  prevC = cC;

  
  //deadband logic
  const long ENC_DEADBAND = 5;   // ignore noise below 5 pulses
  if (abs(deltaA) < ENC_DEADBAND) deltaA = 0;
  if (abs(deltaB) < ENC_DEADBAND) deltaB = 0;
  if (abs(deltaC) < ENC_DEADBAND) deltaC = 0; 
  //deadband logic
  
  long absDeltaA = abs(deltaA);
  long absDeltaB = abs(deltaB);
  long absDeltaC = abs(deltaC);

  bool hasMovement = (deltaA != 0 || deltaB != 0 || deltaC != 0);
  
  if (currentState == IDLE) {
    if (hasMovement) {
      long maxDelta = max(max(absDeltaA, absDeltaB), absDeltaC);
      if (maxDelta == 0) return;
      
      if (maxDelta == absDeltaA) {
        currentState = FOLLOWING_A;
        digitalWrite(ENA2_PIN, LOW);
        digitalWrite(ENA3_PIN, LOW);
        driveMotorsSimultaneously('B', 'C', deltaA, invertMotorC ? -deltaA : deltaA);
      } else if (maxDelta == absDeltaB) {
        currentState = FOLLOWING_B;
        digitalWrite(ENA1_PIN, LOW);
        digitalWrite(ENA3_PIN, LOW);
        driveMotorsSimultaneously('A', 'C', deltaB, deltaB);
      } else {
        currentState = FOLLOWING_C;
        digitalWrite(ENA1_PIN, LOW);
        digitalWrite(ENA2_PIN, LOW);
        driveMotorsSimultaneously('A', 'B', deltaC, deltaC);
      }
      lastChangeTime = millis();
    }
  } else if (currentState == FOLLOWING_A) {
    if (deltaA != 0) {
      driveMotorsSimultaneously('B', 'C', deltaA, invertMotorC ? -deltaA : deltaA);
      lastChangeTime = millis();
    }
  } else if (currentState == FOLLOWING_B) {
    if (deltaB != 0) {
      driveMotorsSimultaneously('A', 'C', deltaB, deltaB);
      lastChangeTime = millis();
    }
  } else if (currentState == FOLLOWING_C) {
    if (deltaC != 0) {
      driveMotorsSimultaneously('A', 'B', deltaC, deltaC);
      lastChangeTime = millis();
    }
  }
  
  // Timeout check
  if (currentState != IDLE && (millis() - lastChangeTime > TIMEOUT_MS)) {
    allEnablesHigh();
    currentState = IDLE;
  }

  // Reset command timeout
  if (commandInProgress && (millis() - lastCommandTime) > COMMAND_TIMEOUT) {
    commandInProgress = false;
    inputBuffer = "";
  }
}

// ---------- ENABLES ----------
void allEnablesHigh() {
  digitalWrite(ENA1_PIN, HIGH);
  digitalWrite(ENA2_PIN, HIGH);
  digitalWrite(ENA3_PIN, HIGH);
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
  
  // Set direction for both motors
  digitalWrite(dirPin1, (steps1 > 0) ? HIGH : LOW);
  digitalWrite(dirPin2, (steps2 > 0) ? HIGH : LOW);
  
  // Calculate maximum steps to synchronize
  long absSteps1 = abs(steps1);
  long absSteps2 = abs(steps2);
  long maxSteps = max(absSteps1, absSteps2);
  
  // Start both PWM timers
  HAL_TIM_PWM_Start(htim1_sel, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(htim2_sel, TIM_CHANNEL_1);
  
  /*// Run until both complete (PWM handles the pulsing)
  for (long i = 0; i < maxSteps; i++) {
    if (i == absSteps1) {
      HAL_TIM_PWM_Stop(htim1_sel, TIM_CHANNEL_1);
    }
    if (i == absSteps2) {
      HAL_TIM_PWM_Stop(htim2_sel, TIM_CHANNEL_1);
    }
    delayMicroseconds(PWM_PERIOD_US);
  }
  */
  delayMicroseconds(maxSteps * PWM_PERIOD_US);
  
  // Safety stop
  HAL_TIM_PWM_Stop(htim1_sel, TIM_CHANNEL_1);
  HAL_TIM_PWM_Stop(htim2_sel, TIM_CHANNEL_1);
}

// ---------- PWM INIT ----------
/* ⚠️ KEEP YOUR ORIGINAL
   TIM1_PWM_Init()
   TIM4_PWM_Init()
   TIM8_PWM_Init()
   EXACTLY AS IS
   (PASTE THEM HERE WITHOUT CHANGE)
*/


// ---------- ENCODER MSP ----------
/* ⚠️ KEEP YOUR ORIGINAL
   HAL_TIM_Encoder_MspInit()
   EXACTLY AS IS
*/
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
  htim1.Init.Prescaler = 0;     // 72MHz/72 = 1MHz
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 65535;       // 1MHz/200 = 5kHz STEP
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
