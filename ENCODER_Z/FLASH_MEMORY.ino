#include <FlashStorage_STM32.h>

const uint16_t ADDR_SIGNATURE = 0;
const uint16_t ADDR_VALUE     = sizeof(int);

const int WRITTEN_SIGNATURE = 0xBEEFDEED;

int storedValue = 0;

void setup() {
  Serial.begin(115200);
  while (!Serial);

  Serial.println("STM32 Flash multi-save test");

  int signature = 0;
  EEPROM.get(ADDR_SIGNATURE, signature);

  if (signature == WRITTEN_SIGNATURE) {
    EEPROM.get(ADDR_VALUE, storedValue);
    Serial.print("Boot: stored value = ");
    Serial.println(storedValue);
  } else {
    Serial.println("Boot: no valid data, init to 0");
    storedValue = 0;
    EEPROM.put(ADDR_SIGNATURE, WRITTEN_SIGNATURE);
    EEPROM.put(ADDR_VALUE, storedValue);
  }

  Serial.println("Commands:");
  Serial.println("  S <number>  -> save new value");
  Serial.println("  R           -> read stored value");
}

void loop() {
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();

    if (cmd.length() == 0) return;

    // Save command: "S 1234"
    if (cmd.charAt(0) == 'S' || cmd.charAt(0) == 's') {
      int spaceIndex = cmd.indexOf(' ');
      if (spaceIndex > 0) {
        String numStr = cmd.substring(spaceIndex + 1);
        int newVal = numStr.toInt();

        storedValue = newVal;
        EEPROM.put(ADDR_VALUE, storedValue);   // write many times ok
        Serial.print("Saved new value to Flash: ");
        Serial.println(storedValue);
      } else {
        Serial.println("Usage: S <number>");
      }
    }
    // Read command: "R"
    else if (cmd == "R" || cmd == "r") {
      int val;
      EEPROM.get(ADDR_VALUE, val);
      Serial.print("Flash stored value = ");
      Serial.println(val);
    }
    else {
      Serial.println("Unknown cmd. Use: S <num> or R");
    }
  }
}