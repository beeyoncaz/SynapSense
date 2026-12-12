#pragma once
#include <Arduino.h>

// Alert state machine
enum AlertState {
  ALERT_IDLE,
  ALERT_ACTIVE,
  ALERT_COOLDOWN
};

// Initialize alert system
void alertInit();

// Update alert state machine
void alertUpdate();

// Trigger a suspected seizure alert
void alertTrigger(uint8_t conf);

// Cancel an active alert
void alertCancel();

// Request cancellation from button or Bluetooth
void alertRequestCancel();

// Update battery percentage
void alertSetBattery(uint8_t pct);

// Return current alert state
AlertState alertState();