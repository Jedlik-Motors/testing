#define Z_PIN PB1   // Z phase pin (EXTI safe)

volatile uint32_t Z_Count = 0;
volatile bool Z_Flag = false;

void Z_ISR() {
  Z_Count++;          // one pulse per revolution
  Z_Flag = true;      // notify main loop
}

void setup() {
  Serial.begin(115200);
  delay(3000);

  pinMode(Z_PIN, INPUT_PULLUP);

  attachInterrupt(digitalPinToInterrupt(Z_PIN), Z_ISR, RISING);

  Serial.println("Z phase initialized");
}

void loop() {
  static uint32_t lastZ = 0;

  if (Z_Flag && Z_Count != lastZ) {
    Serial.print("Z INDEX PULSE → Revolution = ");
    Serial.println(Z_Count);
    lastZ = Z_Count;
    Z_Flag = false;
  }
}