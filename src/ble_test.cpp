#include <Arduino.h>
#include "ble_alert.h"

void setup() {
  Serial.begin(115200);
  bleInit("SynapSense-B");
  Serial.println("advertising");
}

void loop() {
  sendEvent(millis(), 85, 0xFF, EVT_SEIZURE);   // fake event
  delay(5000);
}