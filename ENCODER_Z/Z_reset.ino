#include <Arduino.h>
#include <HardwareTimer.h>

/* ================= TIMER HANDLE ================= */
TIM_HandleTypeDef htim2;   // TIM2 → Encoder (A/B)

/* ================= PINS ================= */
#define ENA_23_PIN PA8
#define Z_PIN      PB1     // Z phase (EXTI safe)

/* ================= CONSTANTS ================= */
#define PULSES_PER_REV 4000.0f
#define DEG_PER_PULSE  (360.0f / PULSES_PER_REV)

/* ================= VARIABLES ================= */
volatile int32_t encoderCount23 = 0;

volatile uint32_t Z_Count = 0;
volatile bool Z_Flag = false;

/* ================= Z INTERRUPT ================= */
void Z_ISR() {
  Z_Count++;          // one pulse per revolution
  Z_Flag = true;
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  delay(3000);

  Serial.println("STM32G4 Encoder + Z Index + Degree Start");

  /* ---- Z PHASE ---- */
  pinMode(Z_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(Z_PIN), Z_ISR, RISING);

  /* ---- STEPPER ENABLE ---- */
  pinMode(ENA_23_PIN, OUTPUT);
  digitalWrite(ENA_23_PIN, HIGH);

  /* ---- TIM2 ENCODER CONFIG ---- */
  TIM_Encoder_InitTypeDef sConfig = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 0xFFFFFFFF;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;

  sConfig.IC1Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter    = 0;

  sConfig.IC2Polarity  = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter    = 0;

  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK) {
    Serial.println("ERROR: TIM2 Encoder Init Failed");
    while (1);
  }

  if (HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK) {
    Serial.println("ERROR: TIM2 Encoder Start Failed");
    while (1);
  }

  Serial.println("Encoder + Z phase initialized");
}

/* ================= LOOP ================= */
void loop() {
  static uint32_t lastZ = 0;

  /* Read encoder (signed) */
  encoderCount23 = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);

  /* ---- Z INDEX LOGIC ---- */
  if (Z_Flag && Z_Count != lastZ) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    encoderCount23 = 0;

    lastZ = Z_Count;
    Z_Flag = false;
  }

  /* ---- DEGREE CALCULATION ---- */
  float degree = encoderCount23 * DEG_PER_PULSE;

  /* ---- SERIAL OUTPUT ---- */
  Serial.print("Encoder NEMA23 : ");
  Serial.print(encoderCount23);
  Serial.print(" | Degree : ");
  Serial.print(degree, 2);
  Serial.print("° | Z count : ");
  Serial.println(Z_Count);

  delay(100);
}

/* ================= MSP INIT FOR TIM2 ================= */
void HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef* htim_encoder)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (htim_encoder->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /*
      TIM2 Encoder Pins
      PA5 -> TIM2_CH1
      PA1 -> TIM2_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
}
