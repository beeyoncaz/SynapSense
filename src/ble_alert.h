#pragma once
#include <Arduino.h>

#define EVT_SEIZURE 1
#define EVT_FAULT   2

// Initialize Bluetooth
void bleInit(const char *name);

// Send readable event message
void sendEvent(
  uint32_t ts,
  uint8_t conf,
  uint8_t batt,
  uint8_t type
);

// Update battery percentage
void bleSetBattery(uint8_t pct);

// Check Bluetooth connection
bool bleConnected();

// Run callback when phone sends "CANCEL"
void bleSetCancelCallback(void (*cb)());