/*
  ARIES V3 - Combined Sensor Bench Integration
  BMI088 (software SPI) + DPS310 (I2C0) + HMC5883L (I2C0) + GPS (UART2)

  Existing verified wiring:
    BMI088: GPIO25=SCK, GPIO26=SDI/MOSI, GPIO27=SDO/MISO,
            GPIO28=accelerometer CSB1, GPIO29=gyro CSB2.
    DPS310: VIN=3V3, GND=GND, SCK=SCL0, SDI=SDA0.
    GPS puck: red=5V, black=GND, green GPS TX -> UART2 RX2,
              yellow GPS RX -> UART2 TX2,
              white SDA -> SDA0, orange SCL -> SCL0.
    HMC5883L compass in GPS puck shares I2C0 with DPS310.

  Important:
    - Bench telemetry only. No motor outputs, arming or flight control.
    - Compass heading is UNCALIBRATED and NOT tilt-compensated.
    - GPS UART signal voltage must be confirmed 3.3V-safe.
    - GPS 5V power input does not imply 5V-tolerant signal pins.
    - Keep propellers removed and propulsion disconnected.
  
  Dependencies:
    Adafruit DPS310
    Adafruit BusIO
    Adafruit Unified Sensor
*/

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_DPS310.h>
#include <math.h>
#include <string.h>

TwoWire Wire(0);
Adafruit_DPS310 dps;

// ---------------- Configuration ----------------
static const uint32_t USB_BAUD = 115200;
static const uint32_t GPS_BAUD = 9600;

static const uint8_t IMU_SCK = 25;
static const uint8_t IMU_MOSI = 26;
static const uint8_t IMU_MISO = 27;
static const uint8_t IMU_ACC_CS = 28;
static const uint8_t IMU_GYR_CS = 29;

static const uint8_t MAG_ADDR = 0x1E;
static const uint32_t IMU_PERIOD_MS = 50;
static const uint32_t BARO_PERIOD_MS = 200;
static const uint32_t MAG_PERIOD_MS = 100;
static const uint32_t GPS_REPORT_MS = 1000;
static const uint32_t STATUS_PERIOD_MS = 2000;

// ---------------- Sensor state ----------------
bool imuOK = false;
bool baroOK = false;
bool compassOK = false;
bool gpsSeen = false;

uint32_t lastIMU = 0;
uint32_t lastBaro = 0;
uint32_t lastMag = 0;
uint32_t lastGPSReport = 0;
uint32_t lastStatus = 0;

float pressureHpa = NAN;
float temperatureC = NAN;
float relativeAltitudeM = NAN;
float referencePressure = 0.0f;
float filteredPressure = 0.0f;
bool altitudeCalibrated = false;
uint8_t baroCalCount = 0;
float baroCalSum = 0.0f;
float baroCalMin = 1200.0f;
float baroCalMax = 300.0f;

int16_t magX = 0, magY = 0, magZ = 0;
float provisionalHeadingDeg = NAN;

// GPS fields
double gpsLatitude = 0.0;
double gpsLongitude = 0.0;
float gpsSpeedKmh = 0.0f;
uint8_t gpsSatellites = 0;
uint8_t gpsFixQuality = 0;
bool gpsFixValid = false;
char nmeaLine[128];
uint8_t nmeaIndex = 0;

// ---------------- BMI088 software SPI ----------------
uint8_t imuTransfer(uint8_t out) {
  uint8_t in = 0;
  for (int bit = 7; bit >= 0; --bit) {
    digitalWrite(IMU_MOSI, (out >> bit) & 1);
    delayMicroseconds(5);
    digitalWrite(IMU_SCK, HIGH);
    delayMicroseconds(5);
    in = (uint8_t)((in << 1) | (digitalRead(IMU_MISO) ? 1 : 0));
    digitalWrite(IMU_SCK, LOW);
  }
  return in;
}

void imuRead(uint8_t cs, uint8_t reg, uint8_t *data, uint8_t len) {
  digitalWrite(cs, LOW);
  delayMicroseconds(5);
  imuTransfer(reg | 0x80);
  if (cs == IMU_ACC_CS) imuTransfer(0x00); // BMI088 accel dummy byte
  for (uint8_t i = 0; i < len; ++i) data[i] = imuTransfer(0x00);
  digitalWrite(cs, HIGH);
  delayMicroseconds(5);
}

uint8_t imuReg(uint8_t cs, uint8_t reg) {
  uint8_t value = 0;
  imuRead(cs, reg, &value, 1);
  return value;
}

void imuWrite(uint8_t cs, uint8_t reg, uint8_t value) {
  digitalWrite(cs, LOW);
  delayMicroseconds(5);
  imuTransfer(reg & 0x7F);
  imuTransfer(value);
  digitalWrite(cs, HIGH);
  delay(5);
}

int16_t readLE16(const uint8_t *b) {
  return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

bool beginIMU() {
  pinMode(IMU_ACC_CS, OUTPUT);
  pinMode(IMU_GYR_CS, OUTPUT);
  pinMode(IMU_SCK, OUTPUT);
  pinMode(IMU_MOSI, OUTPUT);
  pinMode(IMU_MISO, INPUT);

  digitalWrite(IMU_ACC_CS, HIGH);
  digitalWrite(IMU_GYR_CS, HIGH);
  digitalWrite(IMU_SCK, LOW);
  digitalWrite(IMU_MOSI, LOW);
  delay(50);

  (void)imuReg(IMU_ACC_CS, 0x00); // switch accelerometer to SPI mode
  delay(10);

  uint8_t accId = imuReg(IMU_ACC_CS, 0x00);
  uint8_t gyrId = imuReg(IMU_GYR_CS, 0x00);
  Serial.print("BMI088 IDs: ACC=0x");
  Serial.print(accId, HEX);
  Serial.print(" GYR=0x");
  Serial.println(gyrId, HEX);

  if (accId != 0x1E || gyrId != 0x0F) return false;

  imuWrite(IMU_ACC_CS, 0x7C, 0x00);
  imuWrite(IMU_ACC_CS, 0x7D, 0x04);
  delay(50);
  imuWrite(IMU_ACC_CS, 0x40, 0xA8);
  imuWrite(IMU_ACC_CS, 0x41, 0x01); // +/-6g
  imuWrite(IMU_GYR_CS, 0x11, 0x00);
  imuWrite(IMU_GYR_CS, 0x0F, 0x01); // +/-1000 deg/s
  imuWrite(IMU_GYR_CS, 0x10, 0x07); // 100 Hz
  delay(100);

  return true;
}

void updateIMU() {
  uint8_t acc[6], gyro[6];
  imuRead(IMU_ACC_CS, 0x12, acc, 6);
  imuRead(IMU_GYR_CS, 0x02, gyro, 6);

  // Same scale factors as the existing ARIES attitude bench firmware.
  const float accelScale = 1000.0f / 5460.0f; // mg/count, +/-6g
  const float gyroScale = 1000.0f / 32.768f;  // mdps/count, +/-1000 dps

  float ax = readLE16(acc) * accelScale / 1000.0f;
  float ay = readLE16(acc + 2) * accelScale / 1000.0f;
  float az = readLE16(acc + 4) * accelScale / 1000.0f;
  float gx = readLE16(gyro) * gyroScale / 1000.0f;
  float gy = readLE16(gyro + 2) * gyroScale / 1000.0f;
  float gz = readLE16(gyro + 4) * gyroScale / 1000.0f;

  Serial.print("IMU | Accel g: ");
  Serial.print(ax, 3); Serial.print(", ");
  Serial.print(ay, 3); Serial.print(", ");
  Serial.print(az, 3);
  Serial.print(" | Gyro dps: ");
  Serial.print(gx, 2); Serial.print(", ");
  Serial.print(gy, 2); Serial.print(", ");
  Serial.println(gz, 2);
}

// ---------------- DPS310 ----------------
bool beginBarometer() {
  if (!dps.begin_I2C(0x77, &Wire)) return false;
  dps.configurePressure(DPS310_8HZ, DPS310_8SAMPLES);
  dps.configureTemperature(DPS310_8HZ, DPS310_8SAMPLES);
  return true;
}

void updateBarometer() {
  if (!dps.pressureAvailable() || !dps.temperatureAvailable()) return;

  sensors_event_t tempEvent, pressureEvent;
  if (!dps.getEvents(&tempEvent, &pressureEvent)) return;

  float p = pressureEvent.pressure;
  float t = tempEvent.temperature;
  if (!(p >= 300.0f && p <= 1200.0f) || !isfinite(t)) return;

  pressureHpa = p;
  temperatureC = t;

  if (!altitudeCalibrated) {
    baroCalSum += p;
    if (p < baroCalMin) baroCalMin = p;
    if (p > baroCalMax) baroCalMax = p;
    if (++baroCalCount >= 32) {
      if ((baroCalMax - baroCalMin) <= 0.30f) {
        referencePressure = baroCalSum / 32.0f;
        filteredPressure = referencePressure;
        altitudeCalibrated = true;
        relativeAltitudeM = 0.0f;
        Serial.println("DPS310 relative altitude reference established.");
      } else {
        Serial.println("DPS310 baseline unstable; restarting calibration.");
        baroCalCount = 0;
        baroCalSum = 0.0f;
        baroCalMin = 1200.0f;
        baroCalMax = 300.0f;
      }
    }
    return;
  }

  filteredPressure += 0.20f * (p - filteredPressure);
  relativeAltitudeM = 44330.0f *
    (1.0f - powf(filteredPressure / referencePressure, 0.1903f));
}

// ---------------- HMC5883L ----------------
bool magWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

bool beginCompass() {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x0A);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MAG_ADDR, (uint8_t)3) != 3) return false;

  uint8_t idA = Wire.read();
  uint8_t idB = Wire.read();
  uint8_t idC = Wire.read();
  if (idA != 0x48 || idB != 0x34 || idC != 0x33) return false;

  // Same operating configuration as the existing compass test.
  return magWrite(0x00, 0x70) &&
         magWrite(0x01, 0x20) &&
         magWrite(0x02, 0x00);
}

bool readCompass() {
  Wire.beginTransmission(MAG_ADDR);
  Wire.write(0x03);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom((uint8_t)MAG_ADDR, (uint8_t)6) != 6) return false;

  uint8_t b[6];
  for (uint8_t i = 0; i < 6; ++i) b[i] = (uint8_t)Wire.read();

  // HMC5883L register order: X, Z, Y.
  magX = (int16_t)(((uint16_t)b[0] << 8) | b[1]);
  magZ = (int16_t)(((uint16_t)b[2] << 8) | b[3]);
  magY = (int16_t)(((uint16_t)b[4] << 8) | b[5]);

  if (magX == -4096 || magY == -4096 || magZ == -4096) return false;

  // Provisional XY-plane sensor angle only; not a flight heading.
  provisionalHeadingDeg = atan2f((float)magY, (float)magX) * 180.0f / PI;
  if (provisionalHeadingDeg < 0.0f) provisionalHeadingDeg += 360.0f;
  return true;
}

// ---------------- GPS NMEA parsing ----------------
double nmeaCoordinate(const char *value, const char *hemisphere) {
  if (!value || !hemisphere || !value[0]) return 0.0;
  double raw = atof(value);
  int degrees = (int)(raw / 100.0);
  double minutes = raw - (degrees * 100.0);
  double coordinate = degrees + minutes / 60.0;
  if (hemisphere[0] == 'S' || hemisphere[0] == 'W') coordinate = -coordinate;
  return coordinate;
}

uint8_t splitFields(char *line, char *fields[], uint8_t maxFields) {
  uint8_t count = 0;
  if (maxFields == 0) return 0;
  fields[count++] = line;
  for (char *p = line; *p && count < maxFields; ++p) {
    if (*p == ',') {
      *p = '\0';
      fields[count++] = p + 1;
    } else if (*p == '*') {
      *p = '\0';
      break;
    }
  }
  return count;
}

void processNMEA(char *line) {
  if (line[0] != '$') return;

  char copy[128];
  strncpy(copy, line, sizeof(copy) - 1);
  copy[sizeof(copy) - 1] = '\0';

  char *f[20] = {0};
  uint8_t count = splitFields(copy, f, 20);
  if (count < 2) return;

  // Accept GP/GN talker IDs for GGA and RMC.
  if (strstr(f[0], "GGA") && count >= 10) {
    gpsLatitude = nmeaCoordinate(f[2], f[3]);
    gpsLongitude = nmeaCoordinate(f[4], f[5]);
    gpsFixQuality = (uint8_t)atoi(f[6]);
    gpsSatellites = (uint8_t)atoi(f[7]);
    gpsFixValid = gpsFixQuality > 0 &&
                  (gpsLatitude != 0.0 || gpsLongitude != 0.0);
    gpsSeen = true;
  } else if (strstr(f[0], "RMC") && count >= 8) {
    if (f[2][0] == 'A') {
      gpsLatitude = nmeaCoordinate(f[3], f[4]);
      gpsLongitude = nmeaCoordinate(f[5], f[6]);
      gpsSpeedKmh = atof(f[7]) * 1.852f; // knots -> km/h
      gpsFixValid = true;
      gpsSeen = true;
    } else {
      gpsFixValid = false;
    }
  }
}

void updateGPS() {
  while (Serial2.available() > 0) {
    char c = (char)Serial2.read();
    if (c == '\r') continue;
    if (c == '\n') {
      nmeaLine[nmeaIndex] = '\0';
      if (nmeaIndex > 6) processNMEA(nmeaLine);
      nmeaIndex = 0;
    } else if (nmeaIndex < sizeof(nmeaLine) - 1) {
      nmeaLine[nmeaIndex++] = c;
    } else {
      nmeaIndex = 0; // discard overlong/corrupt sentence
    }
  }
}

// ---------------- Output ----------------
void printGPS() {
  Serial.print("GPS | Fix: ");
  Serial.print(gpsFixValid ? "VALID" : "NO FIX");
  Serial.print(" | Quality: ");
  Serial.print(gpsFixQuality);
  Serial.print(" | Satellites: ");
  Serial.print(gpsSatellites);
  if (gpsFixValid) {
    Serial.print(" | Lat: ");
    Serial.print(gpsLatitude, 7);
    Serial.print(" | Lon: ");
    Serial.print(gpsLongitude, 7);
    Serial.print(" | Speed: ");
    Serial.print(gpsSpeedKmh, 2);
    Serial.print(" km/h");
  }
  Serial.println();
}

void printStatus() {
  Serial.println();
  Serial.println("========== ARIES V3 SENSOR HEALTH ==========");
  Serial.print("BMI088: "); Serial.println(imuOK ? "OK" : "NOT DETECTED");
  Serial.print("DPS310: "); Serial.println(baroOK ? "OK" : "NOT DETECTED");
  Serial.print("HMC5883L: "); Serial.println(compassOK ? "OK" : "NOT DETECTED");
  Serial.print("GPS: "); Serial.println(gpsSeen ? (gpsFixValid ? "DATA + FIX" : "DATA, NO FIX") : "NO DATA");
  Serial.println("============================================");
  Serial.println("NOTE: Compass heading is provisional only.");
  Serial.println("NOTE: This is bench telemetry, not flight-control firmware.");
  Serial.println();
}

void setup() {
  Serial.begin(USB_BAUD);
  delay(1200);
  Serial.println();
  Serial.println("ARIES V3 - Combined Sensor Bench Integration");

  // Shared I2C0 bus for DPS310 and compass.
  Wire.begin();
  Wire.setClock(100000);
  delay(100);

  baroOK = beginBarometer();
  compassOK = beginCompass();
  imuOK = beginIMU();

  Serial2.begin(GPS_BAUD);

  Serial.print("DPS310: "); Serial.println(baroOK ? "detected at 0x77" : "not detected");
  Serial.print("HMC5883L: "); Serial.println(compassOK ? "detected at 0x1E" : "not detected");
  Serial.print("BMI088: "); Serial.println(imuOK ? "initialized" : "not detected");
  Serial.println("GPS UART2 started at 9600 baud.");
  Serial.println("Allow GPS to acquire a fix outdoors with clear sky view.");
  Serial.println("Keep the board stationary during initial barometer baseline.");
}

void loop() {
  uint32_t now = millis();

  updateGPS();

  if (imuOK && now - lastIMU >= IMU_PERIOD_MS) {
    lastIMU = now;
    updateIMU();
  }

  if (baroOK && now - lastBaro >= BARO_PERIOD_MS) {
    lastBaro = now;
    updateBarometer();
    if (isfinite(pressureHpa)) {
      Serial.print("BARO | Pressure: ");
      Serial.print(pressureHpa, 2);
      Serial.print(" hPa | Temp: ");
      Serial.print(temperatureC, 2);
      Serial.print(" C | Relative altitude: ");
      if (altitudeCalibrated) Serial.print(relativeAltitudeM, 2);
      else Serial.print("CALIBRATING");
      Serial.println(" m");
    }
  }

  if (compassOK && now - lastMag >= MAG_PERIOD_MS) {
    lastMag = now;
    if (readCompass()) {
      Serial.print("COMPASS | Raw X: ");
      Serial.print(magX);
      Serial.print(" Y: ");
      Serial.print(magY);
      Serial.print(" Z: ");
      Serial.print(magZ);
      Serial.print(" | Provisional XY angle: ");
      Serial.print(provisionalHeadingDeg, 1);
      Serial.println(" deg");
    } else {
      Serial.println("COMPASS | Read error/overflow");
    }
  }

  if (now - lastGPSReport >= GPS_REPORT_MS) {
    lastGPSReport = now;
    printGPS();
  }

  if (now - lastStatus >= STATUS_PERIOD_MS) {
    lastStatus = now;
    printStatus();
  }
}
