#include <Arduino.h>
#include <bluefruit.h>

// Custom 128-bit UUIDs (any random ones work; these are placeholders)
const uint8_t SVC_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                              0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x01};
const uint8_t EVT_UUID[16] = {0x11,0x22,0x33,0x44,0x55,0x66,0x77,0x88,
                              0x99,0xAA,0xBB,0xCC,0xDD,0xEE,0xF0,0x02};

BLEService synapSvc(SVC_UUID);
BLECharacteristic evtChar(EVT_UUID);

uint8_t seqNum = 0;

void sendEvent(uint32_t ts, uint8_t conf, uint8_t batt, uint8_t type) {
  uint8_t pkt[8];
  memcpy(pkt, &ts, 4);
  pkt[4] = conf; pkt[5] = batt; pkt[6] = type; pkt[7] = seqNum++;
  evtChar.write(pkt, 8);               // value readable even when idle
  if (Bluefruit.connected()) evtChar.notify(pkt, 8);   // push to phone
}

void setup() {
  Serial.begin(115200);

  Bluefruit.begin();
  Bluefruit.setTxPower(0);
  Bluefruit.setName("SynapSense-B");   // unique per person: -A, -B, -C

  synapSvc.begin();
  evtChar.setProperties(CHR_PROPS_NOTIFY | CHR_PROPS_READ);
  evtChar.setPermission(SECMODE_OPEN, SECMODE_NO_ACCESS);
  evtChar.setFixedLen(8);
  evtChar.begin();

  Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE);
  Bluefruit.Advertising.addService(synapSvc);
  Bluefruit.ScanResponse.addName();
  Bluefruit.Advertising.restartOnDisconnect(true);
  Bluefruit.Advertising.start(0);      // 0 = advertise forever
  Serial.println("advertising");
}

void loop() {
  // FAKE event every 5 s, just to test the phone side
  sendEvent(millis(), 85, 0xFF, 1);
  delay(5000);
}