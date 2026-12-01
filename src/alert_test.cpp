#include <Arduino.h>
#include "ble_alert.h"
#include "alert.h"

void setup() {
  Serial.begin(115200);
  alertInit();
  bleInit("SynapSense-B");
  Serial.println("ready: send 't' to trigger, 'c' to cancel");
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 't') alertTrigger(90);
    if (c == 'c') alertCancel();
  }
  alertUpdate();
}