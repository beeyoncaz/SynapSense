#pragma once
#include <Arduino.h>

#define EVT_SEIZURE 1   // suspected seizure
#define EVT_FAULT   2   // device or sensor fault

// Start BLE and begin advertising under the given name (e.g. "SynapSense-B")
void bleInit(const char *name);

// Send one 8-byte event packet to the phone (only if connected AND subscribed)
// ts = millis() timestamp, conf = 0-100, batt = 0-100 or 0xFF if unknown
void sendEvent(uint32_t ts, uint8_t conf, uint8_t batt, uint8_t type);

// Update the standard Battery Service (0-100)
void bleSetBattery(uint8_t pct);

// True if a phone is currently connected
bool bleConnected();