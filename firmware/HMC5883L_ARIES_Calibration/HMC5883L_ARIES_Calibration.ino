/*
  ARIES V3 - HMC5883L 3-axis calibration test

  I2C0 is shared with the DPS310:
    HMC5883L SDA -> ARIES SDA0
    HMC5883L SCL -> ARIES SCL0
    DPS310 remains on the same SDA0/SCL0 bus.

  HMC5883L address: 0x1E
  Expected ID registers 0x0A..0x0C: 0x48, 0x34, 0x33

  Calibration:
    - Collects min/max for X, Y and Z over 60 seconds.
    - Computes per-axis hard-iron offsets.
    - Computes first-order per-axis scale correction.
    - Prints corrected field values and both the sensor angle and provisional clockwise heading.

  IMPORTANT:
    This is a bench calibration utility, not a flight-ready compass driver.
    Rotate the module slowly through multiple orientations in 3D.
    Keep it away from motors, ESCs, batteries, steel and magnets.
    The XY angle is not tilt-compensated and is not true-north aligned.
*/

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

TwoWire Wire(0);

static const uint8_t HMC5883L_ADDRESS = 0x1E;
static const uint32_t CALIBRATION_DURATION_MS = 60000UL;
static const uint32_t SAMPLE_INTERVAL_MS = 20UL;
static const uint32_t PROGRESS_INTERVAL_MS = 5000UL;
static const uint32_t OUTPUT_INTERVAL_MS = 200UL;
static const int16_t MINIMUM_AXIS_SPAN = 100;

int16_t minX = 32767, maxX = -32768;
int16_t minY = 32767, maxY = -32768;
int16_t minZ = 32767, maxZ = -32768;

float offsetX = 0.0f, offsetY = 0.0f, offsetZ = 0.0f;
float scaleX = 1.0f, scaleY = 1.0f, scaleZ = 1.0f;

bool calibrationComplete = false;
uint32_t calibrationStartMs = 0;
uint32_t lastSampleMs = 0;
uint32_t lastProgressMs = 0;
uint32_t lastOutputMs = 0;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(HMC5883L_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool readIdentity() {
  Wire.beginTransmission(HMC5883L_ADDRESS);
  Wire.write(0x0A);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t count = Wire.requestFrom(
    (uint8_t)HMC5883L_ADDRESS, (uint8_t)3
  );
  if (count != 3) return false;

  uint8_t idA = Wire.read();
  uint8_t idB = Wire.read();
  uint8_t idC = Wire.read();

  Serial.print("HMC ID: 0x");
  Serial.print(idA, HEX);
  Serial.print(" 0x");
  Serial.print(idB, HEX);
  Serial.print(" 0x");
  Serial.println(idC, HEX);

  return idA == 0x48 && idB == 0x34 && idC == 0x33;
}

bool readMagnetometer(int16_t &x, int16_t &y, int16_t &z) {
  Wire.beginTransmission(HMC5883L_ADDRESS);
  Wire.write(0x03);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t count = Wire.requestFrom(
    (uint8_t)HMC5883L_ADDRESS, (uint8_t)6
  );
  if (count != 6) return false;

  uint8_t data[6];
  for (uint8_t i = 0; i < 6; ++i) {
    data[i] = (uint8_t)Wire.read();
  }

  // HMC5883L data register order is X, Z, Y.
  x = (int16_t)(((uint16_t)data[0] << 8) | data[1]);
  z = (int16_t)(((uint16_t)data[2] << 8) | data[3]);
  y = (int16_t)(((uint16_t)data[4] << 8) | data[5]);

  if (x == -4096 || y == -4096 || z == -4096) return false;
  return true;
}

void resetCalibration() {
  minX = minY = minZ = 32767;
  maxX = maxY = maxZ = -32768;
  offsetX = offsetY = offsetZ = 0.0f;
  scaleX = scaleY = scaleZ = 1.0f;
  calibrationComplete = false;
  calibrationStartMs = millis();
  lastProgressMs = calibrationStartMs;

  Serial.println();
  Serial.println("3D calibration restarted.");
  Serial.println("Rotate slowly through all orientations.");
}

void updateExtrema(int16_t x, int16_t y, int16_t z) {
  if (x < minX) minX = x;
  if (x > maxX) maxX = x;
  if (y < minY) minY = y;
  if (y > maxY) maxY = y;
  if (z < minZ) minZ = z;
  if (z > maxZ) maxZ = z;
}

bool calculateCalibration() {
  int32_t spanX = (int32_t)maxX - minX;
  int32_t spanY = (int32_t)maxY - minY;
  int32_t spanZ = (int32_t)maxZ - minZ;

  Serial.println();
  Serial.println("========== 3D CALIBRATION RANGE ==========");
  Serial.print("X min/max/span: "); Serial.print(minX); Serial.print(" / ");
  Serial.print(maxX); Serial.print(" / "); Serial.println(spanX);
  Serial.print("Y min/max/span: "); Serial.print(minY); Serial.print(" / ");
  Serial.print(maxY); Serial.print(" / "); Serial.println(spanY);
  Serial.print("Z min/max/span: "); Serial.print(minZ); Serial.print(" / ");
  Serial.print(maxZ); Serial.print(" / "); Serial.println(spanZ);

  if (spanX < MINIMUM_AXIS_SPAN ||
      spanY < MINIMUM_AXIS_SPAN ||
      spanZ < MINIMUM_AXIS_SPAN) {
    Serial.println("Calibration coverage is insufficient on one or more axes.");
    Serial.println("Continue rotating through 3D orientations; calibration will retry.");
    return false;
  }

  offsetX = ((float)maxX + (float)minX) * 0.5f;
  offsetY = ((float)maxY + (float)minY) * 0.5f;
  offsetZ = ((float)maxZ + (float)minZ) * 0.5f;

  float halfX = (float)spanX * 0.5f;
  float halfY = (float)spanY * 0.5f;
  float halfZ = (float)spanZ * 0.5f;
  float averageHalfRange = (halfX + halfY + halfZ) / 3.0f;

  scaleX = averageHalfRange / halfX;
  scaleY = averageHalfRange / halfY;
  scaleZ = averageHalfRange / halfZ;

  Serial.println();
  Serial.println("========== COPY THESE CALIBRATION VALUES ==========");
  Serial.print("MAG_OFFSET_X = "); Serial.println(offsetX, 3);
  Serial.print("MAG_OFFSET_Y = "); Serial.println(offsetY, 3);
  Serial.print("MAG_OFFSET_Z = "); Serial.println(offsetZ, 3);
  Serial.print("MAG_SCALE_X  = "); Serial.println(scaleX, 6);
  Serial.print("MAG_SCALE_Y  = "); Serial.println(scaleY, 6);
  Serial.print("MAG_SCALE_Z  = "); Serial.println(scaleZ, 6);
  Serial.println("===================================================");

  Serial.println("Calibration accepted. Corrected values follow.");
  Serial.println("XY-plane angle is sensor-relative; not tilt-compensated or north-aligned.");
  return true;
}

// Reported puck orientation: sensor XY angle is 270 degrees at north.
float levelHeading(float angleDeg) {
  return fmodf(270.0f - angleDeg + 360.0f, 360.0f);
}

void setup() {
  Serial.begin(115200);
  delay(1200);

  Serial.println();
  Serial.println("ARIES V3 - HMC5883L 3D calibration");
  Serial.println("Using I2C0 shared with DPS310.");

  Wire.begin();
  Wire.setClock(100000);
  delay(100);

  if (!readIdentity()) {
    Serial.println("Expected HMC5883L identity was not confirmed at 0x1E.");
    Serial.println("Check I2C0 wiring and compatible device identity.");
    while (true) delay(1000);
  }

  // 8-sample average, 15 Hz output, normal measurement.
  if (!writeRegister(0x00, 0x70) ||
      !writeRegister(0x01, 0x20) ||
      !writeRegister(0x02, 0x00)) {
    Serial.println("Compass configuration failed.");
    while (true) delay(1000);
  }

  Serial.println("Compass initialized.");
  Serial.println("For 60 seconds, slowly tumble/rotate the module in 3D.");
  Serial.println("Expose all sides to different directions; do not only spin flat.");
  Serial.println("Keep away from steel, magnets, motors, ESCs and high-current wires.");
  Serial.println("Send r to restart calibration.");
  resetCalibration();
}

void loop() {
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if (ch == 'r' || ch == 'R') {
      resetCalibration();
    }
  }

  uint32_t now = millis();
  if (now - lastSampleMs < SAMPLE_INTERVAL_MS) return;
  lastSampleMs = now;

  int16_t x, y, z;
  if (!readMagnetometer(x, y, z)) {
    Serial.println("Magnetometer read failed or overflow.");
    delay(20);
    return;
  }

  if (!calibrationComplete) {
    updateExtrema(x, y, z);

    if (now - lastProgressMs >= PROGRESS_INTERVAL_MS) {
      lastProgressMs = now;
      Serial.print("Calibration elapsed: ");
      Serial.print((now - calibrationStartMs) / 1000UL);
      Serial.print(" s | X "); Serial.print(minX); Serial.print(".."); Serial.print(maxX);
      Serial.print(" | Y "); Serial.print(minY); Serial.print(".."); Serial.print(maxY);
      Serial.print(" | Z "); Serial.print(minZ); Serial.print(".."); Serial.println(maxZ);
    }

    if (now - calibrationStartMs >= CALIBRATION_DURATION_MS) {
      calibrationComplete = calculateCalibration();
      if (!calibrationComplete) {
        // Continue collecting; the next range check occurs after another 10 s.
        calibrationStartMs = now - (CALIBRATION_DURATION_MS - 10000UL);
      }
    }
    return;
  }

  if (now - lastOutputMs < OUTPUT_INTERVAL_MS) return;
  lastOutputMs = now;

  float correctedX = ((float)x - offsetX) * scaleX;
  float correctedY = ((float)y - offsetY) * scaleY;
  float correctedZ = ((float)z - offsetZ) * scaleZ;

  if (correctedX == 0.0f && correctedY == 0.0f) {
    Serial.println("Heading unavailable: zero horizontal field.");
    return;
  }
  float sensorPlaneAngle = atan2f(correctedY, correctedX) * 180.0f / PI;
  if (sensorPlaneAngle < 0.0f) sensorPlaneAngle += 360.0f;

  Serial.print("Raw X: "); Serial.print(x);
  Serial.print(" | Y: "); Serial.print(y);
  Serial.print(" | Z: "); Serial.print(z);
  Serial.print(" | Corrected X: "); Serial.print(correctedX, 1);
  Serial.print(" | Y: "); Serial.print(correctedY, 1);
  Serial.print(" | Z: "); Serial.print(correctedZ, 1);
  Serial.print(" | XY sensor angle: ");
  Serial.print(sensorPlaneAngle, 1);
  Serial.print(" deg | Provisional level heading: ");
  float heading = levelHeading(sensorPlaneAngle);
  Serial.print(heading >= 359.95f ? 0.0f : heading, 1);
  Serial.println(" deg");
}
