#include "alert.h"
#include "ble_alert.h"

// Pick the LED: red if the core defines it, else the built-in LED
#ifndef ALERT_LED
  #ifdef LED_RED
    #define ALERT_LED LED_RED
  #else
    #define ALERT_LED LED_BUILTIN
  #endif
#endif

// Timing (tune these)
#define CANCEL_WINDOW_MS    5000    // LED blinks; wearer may cancel
#define CONFIRM_LED_MS      2000    // solid LED after the event is sent
#define COOLDOWN_MS        30000    // ignore new triggers after an event
#define CANCEL_COOLDOWN_MS  15000    // short pause after a cancel

static AlertState state = ALERT_IDLE;
static uint32_t stateStart = 0;
static uint32_t cooldownLen = COOLDOWN_MS;
static bool confirmed = false;
static uint8_t pendingConf = 0;
static uint8_t battery = 0xFF;

static void led(bool on) { digitalWrite(ALERT_LED, on ? LOW : HIGH); } // active LOW

static volatile bool cancelRequested = false;
void alertRequestCancel() { cancelRequested = true; }

void alertInit() {
    pinMode(ALERT_LED, OUTPUT);
    led(false);
    bleSetCancelCallback(alertRequestCancel);
}

void alertSetBattery(uint8_t pct) { battery = pct; }
AlertState alertState() { return state; }

void alertTrigger(uint8_t conf) {
  if (state != ALERT_IDLE) return;          // hysteresis: one event at a time
  pendingConf = conf;
  state = ALERT_ACTIVE;
  stateStart = millis();
  Serial.println("ALERT: active (cancel window open)");
}

void alertCancel() {
  if (state != ALERT_ACTIVE) return;
  led(false);
  confirmed = false;
  state = ALERT_COOLDOWN;
  cooldownLen = CANCEL_COOLDOWN_MS;
  stateStart = millis();
  Serial.println("ALERT: cancelled");
}

void alertUpdate() {
    if (cancelRequested) {
        cancelRequested = false;
        alertCancel();        // does nothing unless we are in the ACTIVE state
    }
    uint32_t now = millis();

    switch (state) {
        case ALERT_IDLE:
        break;

        case ALERT_ACTIVE:
        led(((now - stateStart) / 100) % 2 == 0);        // fast blink
        if (now - stateStart >= CANCEL_WINDOW_MS) {       // not cancelled: confirm
            sendEvent(now, pendingConf, battery, EVT_SEIZURE);
            Serial.println("ALERT: event sent");
            confirmed = true;
            state = ALERT_COOLDOWN;
            cooldownLen = COOLDOWN_MS;
            stateStart = now;
        }
        break;

        case ALERT_COOLDOWN:
        led(confirmed && (now - stateStart) < CONFIRM_LED_MS);   // solid, then off
        if (now - stateStart >= cooldownLen) {
            led(false);
            state = ALERT_IDLE;
            Serial.println("ALERT: ready");
        }
        break;
  }
}