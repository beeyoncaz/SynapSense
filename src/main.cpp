#include <Arduino.h>
#include "LSM6DS3.h"
#include "Wire.h"
#include <arduinoFFT.h>
#include "alert.h"
#include "ble_alert.h"

LSM6DS3 imu(I2C_MODE, 0x6A); // IMU at address 0x6A

// ---------- settings ----------
#define SAMPLE_RATE 50
#define WINDOW_SEC 3
#define WINDOW_SIZE (SAMPLE_RATE * WINDOW_SEC)
#define FFT_SAMPLES 128
#define CHECK_EVERY 25

#define ENERGY_MIN 0.35
#define GYRO_MIN 100.0
#define FREQ_LO 2.0
#define FREQ_HI 8.0
#define TRIGGER_SCORE 16
#define SCORE_MAX 40

#define CANCEL_PIN D1
#define BATTERY_MS 30000

// ---------- data window ----------
float ax[WINDOW_SIZE], ay[WINDOW_SIZE], az[WINDOW_SIZE];
float gx[WINDOW_SIZE], gy[WINDOW_SIZE], gz[WINDOW_SIZE];

float gyroMag[WINDOW_SIZE];

int idx = 0;
bool windowFull = false;

float fx = 0, fy = 0, fz = 1;   // filter memory (x, y, z)
unsigned long sampleCount = 0;

// ---------- FFT ----------
float vReal[FFT_SAMPLES];
float vImag[FFT_SAMPLES];

ArduinoFFT<float> FFT(
  vReal, vImag, FFT_SAMPLES, SAMPLE_RATE
);

// ---------- detector ----------
int score = 0;
uint32_t history = 0;
bool armed = true;

unsigned long lastBattery = 0;

volatile bool sampleFlag = false;


// =============== TIMER1: 50 Hz sampling ===============
// TIMER0 is used by Bluetooth, so we use TIMER1

extern "C" void TIMER1_IRQHandler(void) {
  if (NRF_TIMER1->EVENTS_COMPARE[0]) {
    NRF_TIMER1->EVENTS_COMPARE[0] = 0;
    sampleFlag = true;
  }
}

void setupTimer() {
  NRF_TIMER1->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER1->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER1->PRESCALER = 4;
  NRF_TIMER1->CC[0] = 20000;
  NRF_TIMER1->SHORTS = TIMER_SHORTS_COMPARE0_CLEAR_Msk;
  NRF_TIMER1->INTENSET = TIMER_INTENSET_COMPARE0_Msk;

  NVIC_SetPriority(TIMER1_IRQn, 6);
  NVIC_EnableIRQ(TIMER1_IRQn);

  NRF_TIMER1->TASKS_START = 1;
}


// =============== CANCEL BUTTON ===============

void cancelISR() {
  alertRequestCancel();
}


// =============== BATTERY ===============

uint8_t readBattery() {
  int raw = analogRead(PIN_VBAT);

  float volts =
    raw * 3.6 / 4096.0 * (1510.0 / 510.0);

  int pct = (volts - 3.3) / (4.2 - 3.3) * 100;

  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;

  return pct;
}


// =============== SETUP ===============

void setup() {
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);

  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, HIGH);

  pinMode(CANCEL_PIN, INPUT_PULLUP);

  attachInterrupt(
    digitalPinToInterrupt(CANCEL_PIN),
    cancelISR,
    FALLING
  );

  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);

  analogReadResolution(12);

  Serial.begin(115200);

  alertInit();
  bleInit("SynapSense");

  if (imu.begin() != 0) {
    while (1) {
      Serial.println("IMU error");

      digitalWrite(LED_RED, LOW);
      delay(200);

      digitalWrite(LED_RED, HIGH);
      delay(200);
    }
  }

  Serial.println("IMU ok");

  setupTimer();
}


// =============== CLASSIFIER (every 0.5 s) ===============

void runDetector() {

  // 1) Average of each axis = gravity
  float mx = 0, my = 0, mz = 0, gyroAvg = 0;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    mx += ax[i];
    my += ay[i];
    mz += az[i];
    gyroAvg += gyroMag[i];
  }

  mx /= WINDOW_SIZE;
  my /= WINDOW_SIZE;
  mz /= WINDOW_SIZE;
  gyroAvg /= WINDOW_SIZE;

  // 2) How much each axis shakes (gravity removed)
  float vx = 0, vy = 0, vz = 0;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    vx += (ax[i] - mx) * (ax[i] - mx);
    vy += (ay[i] - my) * (ay[i] - my);
    vz += (az[i] - mz) * (az[i] - mz);
  }

  vx /= WINDOW_SIZE;
  vy /= WINDOW_SIZE;
  vz /= WINDOW_SIZE;

  float energy = sqrt(vx + vy + vz);   // total shaking, any direction

  // Pick the axis that shakes the most
  float *axis = ax;
  float mean = mx;

  if (vy > vx && vy >= vz) {
    axis = ay;
    mean = my;
  }
  else if (vz > vx && vz > vy) {
    axis = az;
    mean = mz;
  }

  // Peak-to-peak on that axis
  float minV = 100;
  float maxV = -100;

  for (int i = 0; i < WINDOW_SIZE; i++) {
    if (axis[i] < minV) minV = axis[i];
    if (axis[i] > maxV) maxV = axis[i];
  }

  float p2p = maxV - minV;

  // 3) FFT on newest 128 samples of that axis
  for (int i = 0; i < FFT_SAMPLES; i++) {

    int k =
      (idx - FFT_SAMPLES + i + WINDOW_SIZE)
      % WINDOW_SIZE;

    vReal[i] = axis[k] - mean;
    vImag[i] = 0;
  }

  FFT.windowing(
    FFTWindow::Hamming,
    FFTDirection::Forward
  );

  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();

  float freq = FFT.majorPeak();

  // 4) Seizure-like only if ALL conditions are true
  bool seizureLike =
    energy >= ENERGY_MIN &&
    gyroAvg >= GYRO_MIN &&
    freq >= FREQ_LO &&
    freq <= FREQ_HI;

  // 5) Score: must keep shaking for a while
  if (seizureLike && score < SCORE_MAX) {
    score++;
  }

  if (!seizureLike && score > 0) {
    score--;
  }

  // Confidence = percentage of last 20 checks
  history =
    (history << 1) | (seizureLike ? 1 : 0);

  uint8_t conf =
    __builtin_popcount(history & 0xFFFFF) * 5;

  // 6) Alert once, reset only after shaking stops
  if (armed &&
      score >= TRIGGER_SCORE &&
      alertState() == ALERT_IDLE) {

    alertTrigger(conf);

    armed = false;
  }

  if (!armed && score == 0) {
    armed = true;
  }

  // Teleplot
  Serial.print(">energy:");
  Serial.println(energy);

  Serial.print(">p2p:");
  Serial.println(p2p);

  Serial.print(">gyro:");
  Serial.println(gyroAvg);

  Serial.print(">freq:");
  Serial.println(freq);

  Serial.print(">score:");
  Serial.println(score);

  Serial.print(">conf:");
  Serial.println(conf);
}


// =============== LOOP ===============

void loop() {

  alertUpdate();

  // Battery every 30 seconds
  if (millis() - lastBattery >= BATTERY_MS ||
      lastBattery == 0) {

    lastBattery = millis();

    uint8_t pct = readBattery();

    alertSetBattery(pct);
    bleSetBattery(pct);
  }

  if (!sampleFlag) return;

  sampleFlag = false;

  // ---- ACQUISITION: read IMU ----
  float rx = imu.readFloatAccelX();
  float ry = imu.readFloatAccelY();
  float rz = imu.readFloatAccelZ();

  gx[idx] = imu.readFloatGyroX();
  gy[idx] = imu.readFloatGyroY();
  gz[idx] = imu.readFloatGyroZ();

  // ---- FILTERING ----
  // Low-pass filter on each axis (~8 Hz cutoff)
  fx = 0.5 * fx + 0.5 * rx;
  fy = 0.5 * fy + 0.5 * ry;
  fz = 0.5 * fz + 0.5 * rz;

  ax[idx] = fx;
  ay[idx] = fy;
  az[idx] = fz;

  // Total rotation (direction doesn't matter)
  gyroMag[idx] = sqrt(
    gx[idx]*gx[idx] +
    gy[idx]*gy[idx] +
    gz[idx]*gz[idx]
  );

  // Total acceleration, for Teleplot only
  float accMag = sqrt(rx*rx + ry*ry + rz*rz);

  Serial.print(">accMag:");
  Serial.println(accMag);

  // Wrap around
  idx = (idx + 1) % WINDOW_SIZE;

  if (idx == 0) {
    windowFull = true;
  }

  sampleCount++;

  // Green blip every 2 seconds = running
  digitalWrite(
    LED_GREEN,
    (sampleCount % 100 < 2) ? LOW : HIGH
  );

  // ---- CLASSIFIER every 0.5 seconds ----
  if (windowFull &&
      sampleCount % CHECK_EVERY == 0) {

    runDetector();
  }
}