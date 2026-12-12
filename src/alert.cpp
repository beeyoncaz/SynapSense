#include "alert.h"
#include "ble_alert.h"

// Pick the LED: red if available
#ifndef ALERT_LED
  #ifdef LED_RED
    #define ALERT_LED LED_RED
  #else
    #define ALERT_LED LED_BUILTIN
  #endif
#endif

// ---------- Timing ----------
#define CANCEL_WINDOW_MS    5000
#define CONFIRM_LED_MS      2000
#define COOLDOWN_MS        30000
#define CANCEL_COOLDOWN_MS  5000

// ---------- Alert state ----------
static AlertState state = ALERT_IDLE;

static uint32_t stateStart = 0;
static uint32_t cooldownLen = COOLDOWN_MS;

static bool confirmed = false;

static uint8_t pendingConf = 0;
static uint8_t battery = 0xFF;

static volatile bool cancelRequested = false;


// =============== LED CONTROL ===============

static void led(bool on) {

  // LED is active LOW
  digitalWrite(ALERT_LED, on ? LOW : HIGH);
}


// =============== REQUEST CANCELLATION ===============

void alertRequestCancel() {

  cancelRequested = true;
}


// =============== INITIALIZATION ===============

void alertInit() {

  pinMode(ALERT_LED, OUTPUT);

  led(false);

  // Connect Bluetooth cancellation to alert system
  bleSetCancelCallback(alertRequestCancel);
}


// =============== BATTERY UPDATE ===============

void alertSetBattery(uint8_t pct) {

  battery = pct;
}


// =============== CURRENT STATE ===============

AlertState alertState() {

  return state;
}


// =============== TRIGGER ALERT ===============

void alertTrigger(uint8_t conf) {

  // Only trigger if alert system is idle
  if (state != ALERT_IDLE) return;

  pendingConf = conf;

  confirmed = false;

  state = ALERT_ACTIVE;

  stateStart = millis();

  // Inform phone that cancellation window is open
  bleSetStatus("Cancel within 5s");

  Serial.println(
    "ALERT: active (cancel window open)"
  );
}


// =============== CANCEL ALERT ===============

void alertCancel() {

  // Cancellation only works during active window
  if (state != ALERT_ACTIVE) return;

  // Reject cancellation after the window expires
  if (millis() - stateStart >= CANCEL_WINDOW_MS) {
    return;
  }

  // Turn off red LED
  led(false);

  confirmed = false;

  state = ALERT_COOLDOWN;

  cooldownLen = CANCEL_COOLDOWN_MS;

  stateStart = millis();

  // Confirm successful cancellation to phone
  bleSetStatus("Alert cancelled");

  Serial.println("ALERT: cancelled");
}


// =============== UPDATE ALERT STATE ===============

void alertUpdate() {

  // Process cancellation request
  if (cancelRequested) {

    cancelRequested = false;

    alertCancel();
  }

  uint32_t now = millis();

  switch (state) {

    // ---------- Normal operation ----------

    case ALERT_IDLE:

      break;


    // ---------- Cancellation window ----------

    case ALERT_ACTIVE:

      // Fast red LED blinking
      led(
        ((now - stateStart) / 100) % 2 == 0
      );

      // Cancellation window expired
      if (now - stateStart >= CANCEL_WINDOW_MS) {

        // Send confirmed classifier event
        sendEvent(
          now,
          pendingConf,
          battery,
          EVT_SEIZURE
        );

        Serial.println("ALERT: event sent");

        confirmed = true;

        state = ALERT_COOLDOWN;

        cooldownLen = COOLDOWN_MS;

        stateStart = now;
      }

      break;


    // ---------- Cooldown ----------

    case ALERT_COOLDOWN:

      // Solid red LED for 2 seconds
      // after an uncancelled alert
      led(
        confirmed &&
        (now - stateStart) < CONFIRM_LED_MS
      );

      // Cooldown finished
      if (now - stateStart >= cooldownLen) {

        led(false);

        confirmed = false;

        state = ALERT_IDLE;

        // Clear previous Bluetooth message
        bleSetStatus("No alert");

        Serial.println("ALERT: ready");
      }

      break;
  }
}