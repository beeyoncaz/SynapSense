#include "ble_alert.h"
#include <bluefruit.h>

static const uint8_t SVC_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                                     0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x01};
static const uint8_t EVT_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                                     0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x02};

static const uint8_t CANCEL_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                                        0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x03};
static BLECharacteristic cancelChar(CANCEL_UUID);
static void (*cancelCb)() = nullptr;

static void cancel_write_cb(uint16_t conn_hdl, BLECharacteristic *chr,
                            uint8_t *data, uint16_t len) {
  (void) conn_hdl; (void) chr;
  if (len < 1 || !cancelCb) return;

  // Accept hex 01, or text starting with c/C (e.g. "CANCEL", "cancel", "c")
  if (data[0] == 0x01 || data[0] == 'c' || data[0] == 'C') {
    cancelCb();
  }
}

void bleSetCancelCallback(void (*cb)()) { cancelCb = cb; }

static BLEService synapSvc(SVC_UUID);
static BLECharacteristic evtChar(EVT_UUID);
static BLEBas blebas;                 // standard Battery Service
static uint8_t seqNum = 0;

static void connect_cb(uint16_t conn_handle) {
  (void) conn_handle;
  Serial.println("BLE connected");
}

static void disconnect_cb(uint16_t conn_handle, uint8_t reason) {
  (void) conn_handle;
  Serial.print("BLE disconnected, reason 0x");
  Serial.println(reason, HEX);
}

void bleInit(const char *name) {
  Bluefruit.autoConnLed(false);       // keep the LED free for seizure alerts
  Bluefruit.begin();
  Bluefruit.setTxPower(0);            // lower = less power, shorter range
  Bluefruit.setName(name);

  Bluefruit.Periph.setConnectCallback(connect_cb);
  Bluefruit.Periph.setDisconnectCallback(disconnect_cb);

  // Standard battery service (phone shows it automatically)
  blebas.begin();
  blebas.write(100);

  // Our custom event service
  synapSvc.begin();
  evtChar.setProperties(CHR_PROPS_NOTIFY | CHR_PROPS_READ);
  evtChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  evtChar.setMaxLen(20);                      // text message, up to 20 characters
  evtChar.setUserDescriptor("Seizure alert"); // label shown in nRF Connect
  evtChar.begin();


  cancelChar.setProperties(CHR_PROPS_WRITE | CHR_PROPS_WRITE_WO_RESP);
  cancelChar.setPermission(SECMODE_NO_ACCESS, SECMODE_OPEN);  // no read, open write
  cancelChar.setMaxLen(20);                   // allow text like "CANCEL"
  cancelChar.setUserDescriptor("Cancel alert");
  cancelChar.setWriteCallback(cancel_write_cb);
  cancelChar.begin();

  // Advertising
  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addTxPower();
  Bluefruit.Advertising.addService(synapSvc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  // Units of 0.625 ms: fast phase 100 ms, slow phase 1 s. Tune for power.
  Bluefruit.Advertising.setInterval(160, 1600);
  Bluefruit.Advertising.setFastTimeout(30);   // seconds in the fast phase
  Bluefruit.Advertising.start(0);             // 0 = advertise forever
}

void sendEvent(uint32_t ts, uint8_t conf, uint8_t batt, uint8_t type) {
  (void) ts;
  char msg[21];                               // max 20 characters + end

  if (type == EVT_SEIZURE) {
    if (batt <= 100) snprintf(msg, sizeof(msg), "SEIZURE %u%% bat%u%%", conf, batt);
    else             snprintf(msg, sizeof(msg), "SEIZURE %u%% bat?", conf);
  } else {
    if (batt <= 100) snprintf(msg, sizeof(msg), "FAULT bat%u%%", batt);
    else             snprintf(msg, sizeof(msg), "FAULT bat?");
  }
  seqNum++;

  evtChar.write(msg);                         // latest value always readable
  if (Bluefruit.connected() && evtChar.notifyEnabled()) {
    evtChar.notify(msg);                      // push only if phone subscribed
  }
}

void bleSetBattery(uint8_t pct) {
  blebas.write(pct);
}

bool bleConnected() {
  return Bluefruit.connected();
}