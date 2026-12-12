#pragma once
#include <Arduino.h>

#define EVT_SEIZURE 1
#define EVT_FAULT   2

// Initialize Bluetooth and begin advertising
void bleInit(const char *name);

// Send readable event message
void sendEvent(
  uint32_t ts,
  uint8_t conf,
  uint8_t batt,
  uint8_t type
);

// Update readable alert status
void bleSetStatus(const char *msg);

// Update standard battery service
void bleSetBattery(uint8_t pct);

// Check whether a phone is connected
bool bleConnected();

// Run callback when phone sends "CANCEL"
void bleSetCancelCallback(void (*cb)());