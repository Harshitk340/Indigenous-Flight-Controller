// ARIES v3 + DPS310 on I2C0.
// VIN -> 3V3, GND -> GND, SCK -> SCL0, SDI -> SDA0.
// Relative altitude only; send 'z' in Serial Monitor to re-zero.
// Requires Adafruit DPS310, Adafruit BusIO, Adafruit Unified Sensor.
#include <Wire.h>
#include <Adafruit_DPS310.h>
#include <math.h>

TwoWire Wire(0);  // VEGA ARIES: explicitly select I2C0.
Adafruit_DPS310 dps;

const uint32_t WARMUP_MS = 10000;
const uint32_t SAMPLE_INTERVAL_MS = 200;
const uint16_t CAL_SAMPLES = 32;
const float MAX_CAL_SPAN = 0.15f;  // hPa; reject unstable reference.
const float FILTER_ALPHA = 0.20f;

uint32_t warmupStart;
uint32_t lastSample;
bool warmedUp = false;
bool calibrated = false;
float referencePressure = 0.0f;
float filteredPressure = 0.0f;
float pressureSum = 0.0f;
float pressureMin = 1200.0f;
float pressureMax = 300.0f;
uint16_t sampleCount = 0;

void startCalibration() {
  calibrated = false;
  pressureSum = 0.0f;
  sampleCount = 0;
  pressureMin = 1200.0f;
  pressureMax = 300.0f;
  Serial.println("Calibrating: keep sensor still at reference height.");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("ARIES v3 - DPS310 relative altitude calibration");
  if (!dps.begin_I2C(0x77, &Wire)) {
    Serial.println("DPS310 not found. Check I2C0 wiring and address.");
    while (1) delay(1000);
  }
  dps.configurePressure(DPS310_8HZ, DPS310_8SAMPLES);
  dps.configureTemperature(DPS310_8HZ, DPS310_8SAMPLES);
  Serial.println("DPS310 detected. Warming up for 10 seconds...");
  warmupStart = millis();
  lastSample = warmupStart;
}

void loop() {
  // Discard line endings; accept either lowercase or uppercase Z.
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if ((ch == 'z' || ch == 'Z') && warmedUp) {
      startCalibration();
    }
  }

  uint32_t now = millis();
  if (now - lastSample < SAMPLE_INTERVAL_MS) return;
  if (!dps.pressureAvailable() || !dps.temperatureAvailable()) return;
  lastSample = now;

  sensors_event_t tEvent, pEvent;
  if (!dps.getEvents(&tEvent, &pEvent)) {
    Serial.println("Read failed");
    return;
  }

  float p = pEvent.pressure;       // hPa
  float t = tEvent.temperature;    // degrees C
  if (!(p >= 300.0f && p <= 1200.0f) || !isfinite(t)) {
    Serial.println("Invalid reading");
    return;
  }

  // Read and discard the warm-up samples.
  if (!warmedUp) {
    if (now - warmupStart < WARMUP_MS) return;
    warmedUp = true;
    startCalibration();
  }

  // Record a stable local reference rather than a fixed sea-level value.
  if (!calibrated) {
    pressureSum += p;
    if (p < pressureMin) pressureMin = p;
    if (p > pressureMax) pressureMax = p;
    sampleCount++;
    if (sampleCount < CAL_SAMPLES) return;

    if (pressureMax - pressureMin > MAX_CAL_SPAN) {
      Serial.println("Pressure unstable. Retrying calibration...");
      startCalibration();
      return;
    }
    referencePressure = pressureSum / CAL_SAMPLES;
    filteredPressure = referencePressure;
    calibrated = true;
    Serial.print("Reference pressure: ");
    Serial.print(referencePressure, 3);
    Serial.println(" hPa");
    Serial.println("Calibration complete. Relative altitude: 0.00 m");
    Serial.println("Send z to reset altitude again.");
    return;
  }

  // Low-pass filter pressure and estimate height above reference.
  filteredPressure += FILTER_ALPHA * (p - filteredPressure);
  float altitude = 44330.0f *
      (1.0f - powf(filteredPressure / referencePressure, 0.1903f));

  Serial.print("Pressure: ");
  Serial.print(p, 2);
  Serial.print(" hPa | Temp: ");
  Serial.print(t, 2);
  Serial.print(" C | Relative altitude: ");
  Serial.print(altitude, 2);
  Serial.println(" m");
}
