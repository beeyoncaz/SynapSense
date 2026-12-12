#include "ble_alert.h"
#include <bluefruit.h>
#include <stdio.h>
#include <string.h>

static const uint8_t SVC_UUID[16] = {
  0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
  0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x01
};

static const uint8_t EVT_UUID[16] = {
  0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
  0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x02
};

static const uint8_t CANCEL_UUID[16] = {
  0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
  0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x03
};

static BLECharacteristic cancelChar(CANCEL_UUID);
static void (*cancelCb)() = nullptr;

static BLEService synapSvc(SVC_UUID);
static BLECharacteristic evtChar(EVT_UUID);
static BLEBas blebas;


// =============== CANCEL CALLBACK ===============

static void cancel_write_cb(
  uint16_t conn_hdl,
  BLECharacteristic *chr,
  uint8_t *data,
  uint16_t len
) {
  (void) conn_hdl;
  (void) chr;

  // Accept readable text command: CANCEL
  if (len == 6 &&
      memcmp(data, "CANCEL", 6) == 0) {

    Serial.println("Cancel command received");

    if (cancelCb) {
      cancelCb();
    }
  }
}

void bleSetCancelCallback(void (*cb)()) {
  cancelCb = cb;
}


// =============== CONNECTION CALLBACKS ===============

static void connect_cb(uint16_t conn_handle) {
  (void) conn_handle;

  Serial.println("BLE connected");
}

static void disconnect_cb(
  uint16_t conn_handle,
  uint8_t reason
) {
  (void) conn_handle;
  (void) reason;

  Serial.println("BLE disconnected");
}


// =============== BLE INITIALIZATION ===============

void bleInit(const char *name) {

  Bluefruit.autoConnLed(false);

  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  Bluefruit.setName(name);

  Bluefruit.Periph.setConnectCallback(connect_cb);
  Bluefruit.Periph.setDisconnectCallback(disconnect_cb);

  // Standard battery service
  blebas.begin();
  blebas.write(100);

  // Custom SynapSense service
  synapSvc.begin();

  // ---------- Seizure Alert ----------

  evtChar.setProperties(
    CHR_PROPS_NOTIFY | CHR_PROPS_READ
  );

  evtChar.setPermission(
    SECMODE_OPEN,
    SECMODE_NO_ACCESS
  );

  // Text message, maximum 20 bytes
  evtChar.setMaxLen(20);

  evtChar.setUserDescriptor("Seizure Alert");

  evtChar.begin();

  // Initial readable status
  const char *initialMsg = "No alert";

  evtChar.write(
    (const uint8_t*)initialMsg,
    strlen(initialMsg)
  );

  // ---------- Cancel Alert ----------

  cancelChar.setProperties(
    CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP
  );

  cancelChar.setPermission(
    SECMODE_NO_ACCESS,
    SECMODE_OPEN
  );

  // Accept the six-letter CANCEL command
  cancelChar.setMaxLen(6);

  cancelChar.setUserDescriptor("Cancel Alert");

  cancelChar.setWriteCallback(cancel_write_cb);

  cancelChar.begin();

  // ---------- Advertising ----------

  Bluefruit.Advertising.addFlags(
    BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE
  );

  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(synapSvc);

  Bluefruit.ScanResponse.addName();

  Bluefruit.Advertising.restartOnDisconnect(true);

  Bluefruit.Advertising.setInterval(160, 1600);
  Bluefruit.Advertising.setFastTimeout(30);
  Bluefruit.Advertising.start(0);
}


// =============== UPDATE ALERT STATUS ===============

void bleSetStatus(const char *msg) {

  if (msg == nullptr) return;

  uint16_t len = strlen(msg);

  // Keep within BLE characteristic limit
  if (len > 20) {
    len = 20;
  }

  // Store latest readable status
  evtChar.write(
    (const uint8_t*)msg,
    len
  );

  // Notify connected and subscribed phone
  if (Bluefruit.connected() &&
      evtChar.notifyEnabled()) {

    evtChar.notify(
      (const uint8_t*)msg,
      len
    );
  }

  Serial.print("BLE status: ");
  Serial.println(msg);
}


// =============== SEND READABLE EVENT ===============

void sendEvent(
  uint32_t ts,
  uint8_t conf,
  uint8_t batt,
  uint8_t type
) {

  (void) ts;
  (void) batt;

  char msg[21];

  if (conf > 100) {
    conf = 100;
  }

  if (type == EVT_SEIZURE) {

    // Example: Seizure alert! C:85%
    snprintf(
      msg,
      sizeof(msg),
      "Seizure alert! C:%u%%",
      (unsigned int)conf
    );

    // Keep 100% confidence within 20 bytes
    if (conf == 100) {

      snprintf(
        msg,
        sizeof(msg),
        "Seizure alert! 100%%"
      );
    }

  } else if (type == EVT_FAULT) {

    snprintf(
      msg,
      sizeof(msg),
      "Sensor fault!"
    );

  } else {

    snprintf(
      msg,
      sizeof(msg),
      "Unknown event"
    );
  }

  // Store and transmit the event
  bleSetStatus(msg);
}


// =============== BATTERY UPDATE ===============

void bleSetBattery(uint8_t pct) {
  blebas.write(pct);
}


// =============== CONNECTION STATUS ===============

bool bleConnected() {
  return Bluefruit.connected();
}