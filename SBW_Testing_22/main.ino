#include "SBW.h"

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(1000);
  Serial.println("STM32_READY");
  maininit();
}

void loop() {
  currA = __HAL_TIM_GET_COUNTER(&htim2);
  currB = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
  currC = __HAL_TIM_GET_COUNTER(&htim5);

  Serial.print("M");
  if      (currentState == FOLLOWING_A) Serial.print("A");
  else if (currentState == FOLLOWING_B) Serial.print("B");
  else if (currentState == FOLLOWING_C) Serial.print("C");
  else                                  Serial.print("-");

  Serial.print(" | A ");      Serial.print(posA);
  Serial.print("/");          Serial.print(targetA);
  Serial.print(" err ");      Serial.print(targetA - posA);
  Serial.print(" | B ");      Serial.print(posB);
  Serial.print("/");          Serial.print(targetB);
  Serial.print(" err ");      Serial.print(targetB - posB);
  Serial.print(" | C ");      Serial.print(posC);
  Serial.print("/");          Serial.print(targetC);
  Serial.print(" err ");      Serial.println(targetC - posC);

  enable(currA,currB,currC);

  // Small delay to prevent overwhelming the CPU
  delay(1);
}