#include "SBW.h"

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  Serial.println("STM32_READY");
  maininit();
}

void loop() {

  //long currA, currB, currC;
  currA = __HAL_TIM_GET_COUNTER(&htim2);
  currB = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
  currC = __HAL_TIM_GET_COUNTER(&htim5);


  Serial.print("Encoder NEMA23 (TIM2): ");
  Serial.print(currA);
  Serial.print(" | NEMA34 #1 (TIM3): ");
  Serial.print(currB);
  Serial.print(" | NEMA34 #2 (TIM5): ");
  Serial.println(currC);

  enable(currA,currB,currC);
  
  // Small delay to prevent overwhelming the CPU
  delay(1);
}
