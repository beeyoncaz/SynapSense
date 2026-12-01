#pragma once
#include <Arduino.h>

enum AlertState { ALERT_IDLE, ALERT_ACTIVE, ALERT_COOLDOWN };

void alertInit();                    // call once in setup()
void alertTrigger(uint8_t conf);     // detector calls this when it fires
void alertCancel();                  // wearer cancels during the cancel window
void alertUpdate();                  // call every loop(), never blocks
void alertSetBattery(uint8_t pct);   // 0-100, or 0xFF if unknown
void alertRequestCancel();   // safe to call from the BLE callback
AlertState alertState();