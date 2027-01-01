// ARIES v3 + DPS310 breakout: standalone bench test via I2C0.
// Wiring: 3V3 -> VIN, GND -> GND, SCL0 -> SCK, SDA0 -> SDI.
// Requires Adafruit DPS310 and its dependencies.
#include <Wire.h>
#include <Adafruit_DPS310.h>
#include <math.h>

Adafruit_DPS310 dps;
float referencePressure = 0.0f;
float pressureSum = 0.0f;
uint8_t baselineCount = 0;
const uint8_t BASELINE_SAMPLES = 16;

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("ARIES v3 - DPS310 test");

  if (!dps.begin_I2C(0x77)) {
    Serial.println("DPS310 not found at 0x77. Check I2C wiring/address.");
    while (1) {
      delay(1000);
    }
  }

  dps.configurePressure(DPS310_8HZ, DPS310_8SAMPLES);
  dps.configureTemperature(DPS310_8HZ, DPS310_8SAMPLES);
  Serial.println("DPS310 detected. Keep sensor still for altitude reference.");
}

void loop() {
  if (!dps.pressureAvailable() || !dps.temperatureAvailable()) {
    delay(10);
    return;
  }

  sensors_event_t temperatureEvent, pressureEvent;
  if (!dps.getEvents(&temperatureEvent, &pressureEvent)) {
    Serial.println("Sensor read failed.");
    delay(200);
    return;
  }

  float pressure = pressureEvent.pressure; // hPa
  float temperature = temperatureEvent.temperature; // deg C
  if (!(pressure >= 300.0f && pressure <= 1200.0f) ||
      !isfinite(temperature)) {
    Serial.println("Invalid sensor reading.");
    delay(200);
    return;
  }

  // Estimate local reference pressure from initial readings.
  if (baselineCount < BASELINE_SAMPLES) {
    pressureSum += pressure;
    baselineCount++;
    if (baselineCount == BASELINE_SAMPLES) {
      referencePressure = pressureSum / BASELINE_SAMPLES;
      Serial.println("Altitude reference set.");
    }
    delay(200);
    return;
  }

  // Approximate relative altitude using the standard atmosphere.
  float altitude = 44330.0f *
      (1.0f - powf(pressure / referencePressure, 0.1903f));

  Serial.print("Pressure: ");
  Serial.print(pressure, 2);
  Serial.print(" hPa | Temp: ");
  Serial.print(temperature, 2);
  Serial.print(" C | Relative altitude: ");
  Serial.print(altitude, 2);
  Serial.println(" m");

  delay(200);
}
