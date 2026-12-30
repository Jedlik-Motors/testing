#include "SBW.h"

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  Serial.println("STM32_READY");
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

  pwminit();
}

void loop() {

  
  currA = __HAL_TIM_GET_COUNTER(&htim2);
  currB = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
  currC = __HAL_TIM_GET_COUNTER(&htim5);


  Serial.print("Encoder NEMA23 (TIM2): ");
  Serial.print(currA);
  Serial.print(" | NEMA34 #1 (TIM3): ");
  Serial.print(currB);
  Serial.print(" | NEMA34 #2 (TIM5): ");
  Serial.print(currC);
  Serial.print(" | PosA: "); Serial.print(posA);
  Serial.print(" | PosB: "); Serial.print(posB);
  Serial.print(" | PosC: "); Serial.println(posC);



  enable(currA,currB,currC);
  
  // Small delay to prevent overwhelming the CPU
  delay(1);
}
