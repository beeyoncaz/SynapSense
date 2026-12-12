#include <Arduino.h>
#include "LSM6DS3.h"
#include "Wire.h"
#include <arduinoFFT.h>
#include "alert.h"
#include "ble_alert.h"

LSM6DS3 imu(I2C_MODE, 0x6A);	// IMU at address 0x6A

// ---------- settings ----------
#define SAMPLE_RATE 50	// 50 samples per second
#define WINDOW_SEC 3	// keep 3 seconds of data
#define WINDOW_SIZE (SAMPLE_RATE * WINDOW_SEC)	// 150 samples
#define FFT_SAMPLES 128	// FFT size (power of 2)
#define CHECK_EVERY 25	// check every 25 samples = 0.5 s

#define ENERGY_MIN 0.35	// shaking must be at least this strong (g)
#define GYRO_MIN 100.0	// wrist must rotate at least this much (deg/s)
#define FREQ_LO 2.0	// seizure shaking is 2-8 Hz
#define FREQ_HI 8.0
#define TRIGGER_SCORE 16	// ~8 s of shaking -> alert
#define SCORE_MAX 40

#define CANCEL_PIN D1	// cancel button: D1 -> button -> GND
#define BATTERY_MS 30000	// check battery every 30 s

// ---------- data window ----------
float ax[WINDOW_SIZE], ay[WINDOW_SIZE], az[WINDOW_SIZE];	// filtered accel (g)
float gx[WINDOW_SIZE], gy[WINDOW_SIZE], gz[WINDOW_SIZE];	// gyro (deg/s)
float gyroMag[WINDOW_SIZE];	// gyro strength
int idx = 0;	// next slot to fill
bool windowFull = false;

float fx = 0, fy = 0, fz = 1;	// filter memory (x, y, z)
unsigned long sampleCount = 0;

// ---------- FFT ----------
float vReal[FFT_SAMPLES];
float vImag[FFT_SAMPLES];
ArduinoFFT<float> FFT(vReal, vImag, FFT_SAMPLES, SAMPLE_RATE);

// ---------- detector ----------
int score = 0;	// goes up while shaking, down when not
uint32_t history = 0;	// last 20 checks (1 = seizure-like)
bool armed = true;	// only one alert per event
unsigned long lastBattery = 0;

volatile bool sampleFlag = false;	// set by timer every 20 ms


// =============== TIMER1: 50 Hz sampling ===============
// TIMER0 is used by Bluetooth, so we use TIMER1
extern "C" void TIMER1_IRQHandler(void) {
  if (NRF_TIMER1->EVENTS_COMPARE[0]) {
    NRF_TIMER1->EVENTS_COMPARE[0] = 0;	// clear flag
    sampleFlag = true;	// time to read IMU
  }
}

void setupTimer() {
  NRF_TIMER1->MODE = TIMER_MODE_MODE_Timer;
  NRF_TIMER1->BITMODE = TIMER_BITMODE_BITMODE_32Bit;
  NRF_TIMER1->PRESCALER = 4;	// 16 MHz / 16 = 1 MHz (1 us per tick)
  NRF_TIMER1->CC[0] = 20000;	// 20000 us = 20 ms
  NRF_TIMER1->SHORTS = TIMER_SHORTS_COMPARE0_CLEAR_Msk;	// restart at 20000
  NRF_TIMER1->INTENSET = TIMER_INTENSET_COMPARE0_Msk;	// interrupt at 20000
  NVIC_SetPriority(TIMER1_IRQn, 6);	// low priority (Bluetooth first)
  NVIC_EnableIRQ(TIMER1_IRQn);
  NRF_TIMER1->TASKS_START = 1;
}

// Button pressed = cancel (same as phone cancel)
void cancelISR() {
  alertRequestCancel();
}

// Battery % (battery goes through a 1M/510k divider)
uint8_t readBattery() {
  int raw = analogRead(PIN_VBAT);
  float volts = raw * 3.6 / 4096.0 * (1510.0 / 510.0);
  int pct = (volts - 3.3) / (4.2 - 3.3) * 100;	// 3.3 V = 0%, 4.2 V = 100%
  if (pct < 0) pct = 0;
  if (pct > 100) pct = 100;
  return pct;
}


// =============== SETUP ===============
void setup() {
  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_GREEN, HIGH);	// off (LEDs are active LOW)
  digitalWrite(LED_BLUE, HIGH);	// red LED is used by alert code

  pinMode(CANCEL_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(CANCEL_PIN), cancelISR, FALLING);

  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);	// turn on battery reading
  analogReadResolution(12);	// 0-4095

  Serial.begin(115200);

  alertInit();	// teammate
  bleInit("SynapSense");	// teammate

  if (imu.begin() != 0) {	// IMU not found: blink red forever
    while (1) {
      Serial.println("IMU error");
      digitalWrite(LED_RED, LOW);
      delay(200);
      digitalWrite(LED_RED, HIGH);
      delay(200);
    }
  }
  Serial.println("IMU ok");

  setupTimer();	// start sampling
}


// =============== CLASSIFIER (every 0.5 s) ===============
void runDetector() {
  // 1) average of each axis = gravity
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

  // 2) how much each axis shakes (variance, gravity removed)
  float vx = 0, vy = 0, vz = 0;
  for (int i = 0; i < WINDOW_SIZE; i++) {
    vx += (ax[i] - mx) * (ax[i] - mx);
    vy += (ay[i] - my) * (ay[i] - my);
    vz += (az[i] - mz) * (az[i] - mz);
  }
  vx /= WINDOW_SIZE;
  vy /= WINDOW_SIZE;
  vz /= WINDOW_SIZE;
  float energy = sqrt(vx + vy + vz);	// total shaking (g), any direction

  // pick the axis that shakes the most
  float *axis = ax;
  float mean = mx;
  if (vy > vx && vy >= vz) { axis = ay; mean = my; }
  else if (vz > vx && vz > vy) { axis = az; mean = mz; }

  // peak-to-peak on that axis
  float minV = 100, maxV = -100;
  for (int i = 0; i < WINDOW_SIZE; i++) {
    if (axis[i] < minV) minV = axis[i];
    if (axis[i] > maxV) maxV = axis[i];
  }
  float p2p = maxV - minV;	// peak-to-peak (g)

  // 3) how fast is the shaking (FFT on newest 128 samples of that axis)
  for (int i = 0; i < FFT_SAMPLES; i++) {
    int k = (idx - FFT_SAMPLES + i + WINDOW_SIZE) % WINDOW_SIZE;
    vReal[i] = axis[k] - mean;
    vImag[i] = 0;
  }
  FFT.windowing(FFTWindow::Hamming, FFTDirection::Forward);
  FFT.compute(FFTDirection::Forward);
  FFT.complexToMagnitude();
  float freq = FFT.majorPeak();	// strongest frequency (Hz)

  // 4) seizure-like only if ALL are true
  bool seizureLike = energy >= ENERGY_MIN && gyroAvg >= GYRO_MIN && freq >= FREQ_LO && freq <= FREQ_HI;

  // 5) score: must keep shaking for a while
  if (seizureLike && score < SCORE_MAX) score++;
  if (!seizureLike && score > 0) score--;

  // confidence = % of last 10 s that was seizure-like
  history = (history << 1) | (seizureLike ? 1 : 0);
  uint8_t conf = __builtin_popcount(history & 0xFFFFF) * 5;

  // 6) alert once, reset only after shaking stops
  if (armed && score >= TRIGGER_SCORE && alertState() == ALERT_IDLE) {
    alertTrigger(conf);	// teammate: blink, cancel window, send
    armed = false;
  }
  if (!armed && score == 0) armed = true;

  // Teleplot
  Serial.print(">energy:"); Serial.println(energy);
  Serial.print(">p2p:"); Serial.println(p2p);
  Serial.print(">gyro:"); Serial.println(gyroAvg);
  Serial.print(">freq:"); Serial.println(freq);
  Serial.print(">score:"); Serial.println(score);
  Serial.print(">conf:"); Serial.println(conf);
}


// =============== LOOP ===============
void loop() {
  alertUpdate();	// teammate

  // battery every 30 s
  if (millis() - lastBattery >= BATTERY_MS || lastBattery == 0) {
    lastBattery = millis();
    uint8_t pct = readBattery();
    alertSetBattery(pct);
    bleSetBattery(pct);
  }

  if (!sampleFlag) return;	// wait for timer
  sampleFlag = false;

  // ---- ACQUISITION: read IMU ----
  float rx = imu.readFloatAccelX();
  float ry = imu.readFloatAccelY();
  float rz = imu.readFloatAccelZ();
  gx[idx] = imu.readFloatGyroX();
  gy[idx] = imu.readFloatGyroY();
  gz[idx] = imu.readFloatGyroZ();

  // ---- FILTERING ----
  // low-pass filter on each axis: smooths noise (~8 Hz cutoff)
  fx = 0.5 * fx + 0.5 * rx;
  fy = 0.5 * fy + 0.5 * ry;
  fz = 0.5 * fz + 0.5 * rz;
  ax[idx] = fx;
  ay[idx] = fy;
  az[idx] = fz;

  // total rotation (direction doesn't matter)
  gyroMag[idx] = sqrt(gx[idx]*gx[idx] + gy[idx]*gy[idx] + gz[idx]*gz[idx]);

  float accMag = sqrt(rx*rx + ry*ry + rz*rz);	// for Teleplot only
  Serial.print(">accMag:"); Serial.println(accMag);

  idx = (idx + 1) % WINDOW_SIZE;	// wrap around
  if (idx == 0) windowFull = true;
  sampleCount++;

  // green blip every 2 s = running
  digitalWrite(LED_GREEN, (sampleCount % 100 < 2) ? LOW : HIGH);

  // ---- CLASSIFIER every 0.5 s ----
  if (windowFull && sampleCount % CHECK_EVERY == 0) runDetector();
}