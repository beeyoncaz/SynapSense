#include <Arduino.h>
#include "LSM6DS3.h"
#include "Wire.h"
#include <arduinoFFT.h>
#include "alert.h"
#include "ble_alert.h"
#include <math.h>

LSM6DS3 imu(I2C_MODE, 0x6A);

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

// ---------- Person C: settings ----------
#define CAL_SAMPLES 150

// 0 = Teleplot
// 1 = CSV data collection
// 2 = Classifier PASS/FAIL diagnostics
#define OUTPUT_MODE 0

// ---------- data window ----------
float ax[WINDOW_SIZE], ay[WINDOW_SIZE], az[WINDOW_SIZE];
float gx[WINDOW_SIZE], gy[WINDOW_SIZE], gz[WINDOW_SIZE];

float gyroMag[WINDOW_SIZE];

int idx = 0;
bool windowFull = false;

float fx = 0, fy = 0, fz = 1;
unsigned long sampleCount = 0;

// ---------- Person C: calibration ----------
float gxOffset = 0;
float gyOffset = 0;
float gzOffset = 0;

bool sensorFault = false;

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


// =============== PERSON C: STARTUP CALIBRATION ===============

void calibrateIMU() {

  while (true) {

    float sumX = 0;
    float sumY = 0;
    float sumZ = 0;

    float firstGX = 0;
    float firstGY = 0;
    float firstGZ = 0;

    bool movementDetected = false;

    Serial.println("Calibrating IMU. Keep device still.");

    // Solid blue LED during calibration
    digitalWrite(LED_BLUE, LOW);

    delay(1000);

    for (int i = 0; i < CAL_SAMPLES; i++) {

      float rx = imu.readFloatGyroX();
      float ry = imu.readFloatGyroY();
      float rz = imu.readFloatGyroZ();

      if (i == 0) {
        firstGX = rx;
        firstGY = ry;
        firstGZ = rz;
      }

      // Reject movement or invalid readings
      if (!isfinite(rx) ||
          !isfinite(ry) ||
          !isfinite(rz) ||
          fabs(rx - firstGX) > 3.0 ||
          fabs(ry - firstGY) > 3.0 ||
          fabs(rz - firstGZ) > 3.0 ||
          sqrt(rx*rx + ry*ry + rz*rz) > 10.0) {

        movementDetected = true;
        break;
      }

      sumX += rx;
      sumY += ry;
      sumZ += rz;

      delay(20);
    }

    digitalWrite(LED_BLUE, HIGH);

    if (movementDetected) {

      Serial.println(
        "Calibration failed: movement or invalid reading"
      );

      // Blink red five times
      for (int i = 0; i < 5; i++) {

        digitalWrite(LED_RED, LOW);
        delay(200);

        digitalWrite(LED_RED, HIGH);
        delay(200);
      }

      // Restart calibration
      continue;
    }

    // Calculate gyroscope offsets
    gxOffset = sumX / CAL_SAMPLES;
    gyOffset = sumY / CAL_SAMPLES;
    gzOffset = sumZ / CAL_SAMPLES;

    Serial.println("Calibration complete");

    Serial.print("gxOffset: ");
    Serial.println(gxOffset, 4);

    Serial.print("gyOffset: ");
    Serial.println(gyOffset, 4);

    Serial.print("gzOffset: ");
    Serial.println(gzOffset, 4);

    break;
  }
}


// =============== PERSON C: SENSOR FAULT DETECTION ===============

bool validReading(float x, float y, float z,
                  float rx, float ry, float rz) {

  // Reject invalid numerical values
  if (!isfinite(x) ||
      !isfinite(y) ||
      !isfinite(z) ||
      !isfinite(rx) ||
      !isfinite(ry) ||
      !isfinite(rz)) {

    return false;
  }

  // Reject suspicious all-zero readings
  if (x == 0 && y == 0 && z == 0 &&
      rx == 0 && ry == 0 && rz == 0) {

    return false;
  }

  return true;
}


// Discard contaminated data window
void resetDataWindow() {

  idx = 0;
  windowFull = false;
  sampleCount = 0;

  // Reset the per-axis filters
  fx = 0;
  fy = 0;
  fz = 1;

  score = 0;
  history = 0;

  // Do not cancel an existing alert
}


// =============== SETUP ===============

void setup() {

  pinMode(LED_GREEN, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  pinMode(LED_RED, OUTPUT);

  // LEDs are active LOW
  digitalWrite(LED_GREEN, HIGH);
  digitalWrite(LED_BLUE, HIGH);
  digitalWrite(LED_RED, HIGH);

  pinMode(CANCEL_PIN, INPUT_PULLUP);

  pinMode(VBAT_ENABLE, OUTPUT);
  digitalWrite(VBAT_ENABLE, LOW);

  analogReadResolution(12);

  Serial.begin(115200);

  if (imu.begin() != 0) {

    // IMU not found: blink red forever
    while (1) {

      Serial.println("IMU error");

      digitalWrite(LED_RED, LOW);
      delay(200);

      digitalWrite(LED_RED, HIGH);
      delay(200);
    }
  }

  Serial.println("IMU ok");

  // Person C: calibrate before starting detection
  calibrateIMU();

  // Initialize alert and Bluetooth
  alertInit();
  bleInit("SynapSense");

  attachInterrupt(
    digitalPinToInterrupt(CANCEL_PIN),
    cancelISR,
    FALLING
  );

  // Person C: CSV header
  #if OUTPUT_MODE == 1

    Serial.println(
      "time_ms,ax,ay,az,gx,gy,gz,accMag"
    );

  #endif

  setupTimer();
}


// =============== CLASSIFIER (every 0.5 s) ===============

void runDetector() {

  // 1) Average of each axis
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

  // 2) How much each axis shakes
  // Variance after removing the window mean
  float vx = 0, vy = 0, vz = 0;

  for (int i = 0; i < WINDOW_SIZE; i++) {

    vx += (ax[i] - mx) * (ax[i] - mx);
    vy += (ay[i] - my) * (ay[i] - my);
    vz += (az[i] - mz) * (az[i] - mz);
  }

  vx /= WINDOW_SIZE;
  vy /= WINDOW_SIZE;
  vz /= WINDOW_SIZE;

  // Total shaking in any direction
  float energy = sqrt(vx + vy + vz);

  // Pick the axis that shakes the most
  float *axis = ax;
  float mean = mx;

  if (vy > vx && vy >= vz) {

    axis = ay;
    mean = my;

  } else if (vz > vx && vz > vy) {

    axis = az;
    mean = mz;
  }

  // Peak-to-peak on the selected axis
  float minV = 100;
  float maxV = -100;

  for (int i = 0; i < WINDOW_SIZE; i++) {

    if (axis[i] < minV) minV = axis[i];
    if (axis[i] > maxV) maxV = axis[i];
  }

  float p2p = maxV - minV;

  // 3) FFT on newest 128 samples
  // Use the axis with the greatest variance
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

  // 4) Seizure-like only if ALL conditions pass
  bool energyOK = energy >= ENERGY_MIN;
  bool gyroOK = gyroAvg >= GYRO_MIN;

  bool freqOK =
    freq >= FREQ_LO &&
    freq <= FREQ_HI;

  bool seizureLike =
    energyOK &&
    gyroOK &&
    freqOK;

  // 5) Accumulated detection score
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

  // 6) Alert once per event
  if (armed &&
      score >= TRIGGER_SCORE &&
      alertState() == ALERT_IDLE) {

    alertTrigger(conf);

    armed = false;
  }

  // Rearm after score returns to zero
  if (!armed && score == 0) {
    armed = true;
  }

  // ========== SERIAL OUTPUT ==========

  #if OUTPUT_MODE == 0

    // Original Teleplot output
    Serial.print(">energy:");
    Serial.println(energy, 4);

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

  #elif OUTPUT_MODE == 2

    // Person C: classifier diagnostics
    Serial.print("Energy: ");
    Serial.print(energy, 4);
    Serial.print(energyOK ? " [PASS]" : " [FAIL]");

    Serial.print(" | Gyro: ");
    Serial.print(gyroAvg, 2);
    Serial.print(gyroOK ? " [PASS]" : " [FAIL]");

    Serial.print(" | Freq: ");
    Serial.print(freq, 2);
    Serial.print(freqOK ? " [PASS]" : " [FAIL]");

    Serial.print(" | Score: ");
    Serial.print(score);

    Serial.print(" | Confidence: ");
    Serial.print(conf);
    Serial.print("%");

    Serial.print(" | Candidate: ");
    Serial.println(seizureLike ? "YES" : "NO");

  #endif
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

  // Wait for timer
  if (!sampleFlag) return;

  sampleFlag = false;

  unsigned long timestamp = millis();

  // ---- ACQUISITION: read IMU ----
  float rx = imu.readFloatAccelX();
  float ry = imu.readFloatAccelY();
  float rz = imu.readFloatAccelZ();

  gx[idx] = imu.readFloatGyroX();
  gy[idx] = imu.readFloatGyroY();
  gz[idx] = imu.readFloatGyroZ();

  // ---- PERSON C: SENSOR VALIDATION ----
  // Validate raw readings before filtering
  if (!validReading(
        rx, ry, rz,
        gx[idx], gy[idx], gz[idx])) {

    if (!sensorFault) {

      Serial.println("Sensor fault: invalid reading");
    }

    sensorFault = true;

    resetDataWindow();

    digitalWrite(LED_GREEN, HIGH);

    return;
  }

  // Person C: sensor recovery
  if (sensorFault) {

    Serial.println("Sensor recovered");

    sensorFault = false;
  }

  // ---- PERSON C: GYROSCOPE CALIBRATION ----
  gx[idx] -= gxOffset;
  gy[idx] -= gyOffset;
  gz[idx] -= gzOffset;

  // ---- FILTERING ----
  // Person A's updated filter: each axis individually
  fx = 0.5 * fx + 0.5 * rx;
  fy = 0.5 * fy + 0.5 * ry;
  fz = 0.5 * fz + 0.5 * rz;

  ax[idx] = fx;
  ay[idx] = fy;
  az[idx] = fz;

  // Total rotation
  gyroMag[idx] = sqrt(
    gx[idx]*gx[idx] +
    gy[idx]*gy[idx] +
    gz[idx]*gz[idx]
  );

  // Raw acceleration magnitude
  float accMag = sqrt(
    rx*rx + ry*ry + rz*rz
  );

  // ---- PERSON C: SERIAL OUTPUT ----

  #if OUTPUT_MODE == 0

    Serial.print(">accMag:");
    Serial.println(accMag);

  #elif OUTPUT_MODE == 1

    // CSV output for Python logger
    // Raw acceleration and calibrated gyroscope
    Serial.print(timestamp);
    Serial.print(",");

    Serial.print(rx, 4);
    Serial.print(",");

    Serial.print(ry, 4);
    Serial.print(",");

    Serial.print(rz, 4);
    Serial.print(",");

    Serial.print(gx[idx], 4);
    Serial.print(",");

    Serial.print(gy[idx], 4);
    Serial.print(",");

    Serial.print(gz[idx], 4);
    Serial.print(",");

    Serial.println(accMag, 4);

  #endif

  // Update circular buffer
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

  // ---- CLASSIFIER every 0.5 s ----
  if (windowFull &&
      sampleCount % CHECK_EVERY == 0) {

    runDetector();
  }
}