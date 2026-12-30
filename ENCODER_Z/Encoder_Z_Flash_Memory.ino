#include <Arduino.h>
#include <HardwareTimer.h>
#include <FlashStorage_STM32.h>

/* ================= FLASH STORAGE ================= */
const uint16_t ADDR_SIGNATURE = 0;
const uint16_t ADDR_ENCODER   = sizeof(int32_t);
const int WRITTEN_SIGNATURE  = 0xBEEFDEED;

/* ================= TIMER HANDLE ================= */
TIM_HandleTypeDef htim2;   // TIM2 → Encoder (A/B)

/* ================= PINS ================= */
#define ENA_23_PIN PA8
#define Z_PIN      PB1

/* ================= CONSTANTS ================= */
#define PULSES_PER_REV 4000.0f
#define DEG_PER_PULSE  (360.0f / PULSES_PER_REV)

/* ================= VARIABLES ================= */
volatile int32_t encoderCount23 = 0;
volatile uint32_t Z_Count = 0;
volatile bool Z_Flag = false;

/* Flash timing */
unsigned long lastFlashSave = 0;
int32_t lastSavedCount = 0;

/* ================= Z INTERRUPT ================= */
void Z_ISR() {
  Z_Count++;
  Z_Flag = true;
}

/* ================= SETUP ================= */
void setup() {
  Serial.begin(115200);
  delay(3000);

  Serial.println("=== STM32 Encoder + Z + Flash (1s Save) ===");

  /* ---------- FLASH READ ---------- */
  int signature = 0;
  EEPROM.get(ADDR_SIGNATURE, signature);

  if (signature == WRITTEN_SIGNATURE) {
    EEPROM.get(ADDR_ENCODER, encoderCount23);
    lastSavedCount = encoderCount23;

    Serial.print("Flash restore encoder = ");
    Serial.println(encoderCount23);
  } else {
    encoderCount23 = 0;
    lastSavedCount = 0;

    EEPROM.put(ADDR_SIGNATURE, WRITTEN_SIGNATURE);
    EEPROM.put(ADDR_ENCODER, encoderCount23);

    Serial.println("No Flash data → init to 0");
  }

  /* ---------- Z PHASE ---------- */
  pinMode(Z_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(Z_PIN), Z_ISR, RISING);

  /* ---------- STEPPER ENABLE ---------- */
  pinMode(ENA_23_PIN, OUTPUT);
  digitalWrite(ENA_23_PIN, HIGH);

  /* ---------- TIM2 ENCODER CONFIG ---------- */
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

  HAL_TIM_Encoder_Init(&htim2, &sConfig);
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);

  /* ---------- RESTORE COUNTER ---------- */
  __HAL_TIM_SET_COUNTER(&htim2, encoderCount23);

  Serial.println("Encoder + Flash restore complete");
}

/* ================= LOOP ================= */
void loop() {
  static uint32_t lastZ = 0;

  /* Read encoder */
  encoderCount23 = (int32_t)__HAL_TIM_GET_COUNTER(&htim2);
  float degree = encoderCount23 * DEG_PER_PULSE;

  /* ---------- Z INDEX (ONLY RESET COUNTER) ---------- */
  if (Z_Flag && Z_Count != lastZ) {
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    encoderCount23 = 0;

    lastZ = Z_Count;
    Z_Flag = false;

    Serial.println("Z pulse detected → Encoder synced to zero");
  }

  /* ---------- FLASH SAVE EVERY 1 SECOND ---------- */
  if (millis() - lastFlashSave >= 1000) {
    lastFlashSave = millis();

    if (encoderCount23 != lastSavedCount) {
      EEPROM.put(ADDR_ENCODER, encoderCount23);
      lastSavedCount = encoderCount23;

      Serial.print("Flash saved encoder = ");
      Serial.println(encoderCount23);
    }
  }

  /* ---------- SERIAL OUTPUT ---------- */
  Serial.print("Encoder : ");
  Serial.print(encoderCount23);
  Serial.print(" | Degree : ");
  Serial.print(degree, 2);
  Serial.print("° | Z : ");
  Serial.println(Z_Count);

  delay(100);
}

/* ================= MSP INIT ================= */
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