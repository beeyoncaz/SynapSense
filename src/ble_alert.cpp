#include "ble_alert.h"
#include <bluefruit.h>

// Custom 128-bit UUIDs (same as in the test sketch)
static const uint8_t SVC_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                                     0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x01};
static const uint8_t EVT_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                                     0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x02};

static BLEService synapSvc(SVC_UUID);
static BLECharacteristic evtChar(EVT_UUID);
static uint8_t seqNum = 0;

void bleInit(const char *name) {
  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  Bluefruit.setName(name);

  synapSvc.begin();
  evtChar.setProperties(CHR_PROPS_NOTIFY | CHR_PROPS_READ);
  evtChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  evtChar.setFixedLen(8);
  evtChar.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(synapSvc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.start(0);
}

void sendEvent(uint32_t ts, uint8_t conf, uint8_t batt, uint8_t type) {
  uint8_t pkt[8];
  memcpy(pkt, &ts, 4);
  pkt[4] = conf;
  pkt[5] = batt;
  pkt[6] = type;
  pkt[7] = seqNum++;
  evtChar.write(pkt, 8);                              // latest value readable
  if (Bluefruit.connected()) evtChar.notify(pkt, 8);  // push to the phone
}

bool bleConnected() {
  return Bluefruit.connected();
}