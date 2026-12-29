// Telemetry-only bench test: ARIES v3 + BMI088 + DPS310 -> Mission Planner.
// Adds attitude estimation, BMI088 SPI recovery, and a Quick-panel BaroAlt_m field.
// Genuine communication faults still stop IMU/ATTITUDE output and report CRITICAL.
// After recovery hold the sensor stationary: yaw is re-zeroed after gyro calibration.
// Assumed board mounting: chip side up, printed sensor +X forward.
// No heading reference: yaw is relative to startup, not a compass heading.
// BMI088 software SPI: GPIO25=SCK, GPIO26=SDI, GPIO27=SDO, GPIO28=CSB1, GPIO29=CSB2.
// Keep existing verified IMU power wiring; use 3.3V logic, never 5V.
// I2C0 wiring: VIN -> 3V3, GND -> GND, SCK -> SCL0, SDI -> SDA0.
// Dependencies: Adafruit DPS310, Adafruit BusIO, Adafruit Unified Sensor.
// No motor outputs, no arming, no command processing.
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_DPS310.h>
#include <math.h>
#include <string.h>

TwoWire Wire(0);
Adafruit_DPS310 dps;

const uint8_t SYS_ID = 1;
const uint8_t COMP_ID = 158; // MAV_COMP_ID_PERIPHERAL (no parameter service)
const uint32_t BAUD = 115200;
uint8_t sequenceNumber = 0;
uint32_t lastHeartbeat = 0;
uint32_t lastPressure = 0;
bool sensorOK = false;
bool haveReading = false;

// GPIO numbers (not physical connector pin numbers).
const uint8_t IMU_SCK = 25;
const uint8_t IMU_MOSI = 26;
const uint8_t IMU_MISO = 27;
const uint8_t IMU_ACC_CS = 28;
const uint8_t IMU_GYR_CS = 29;
bool imuOK = false;
const uint32_t IMU_RETRY_INTERVAL_MS = 2000;
uint32_t lastIMURetry = 0;
uint32_t spiRetryCount = 0;
uint32_t lastRetryWarning = 0;
uint32_t lastConfigCheck = 0;
uint8_t accId = 0, gyrId = 0;
uint32_t lastIMU = 0, lastStatus = 0, pressureStart = 0;
uint16_t calCount = 0;
float calSum = 0, calMin = 1200, calMax = 300;
float pRef = 0, pFiltered = 0;
bool altitudeOK = false;

// Attitude estimator state: unit quaternion from body FRD to local NED.
// Native sensor axes are +X forward, +Y left, +Z up for assumed mounting.
const float DEG_TO_RAD_F = 0.01745329251994329577f;
const float GRAVITY_GAIN = 2.0f;
const uint16_t GYRO_CAL_SAMPLES = 60;
bool attitudeReady = false;
uint16_t gyroCalCount = 0;
float gyroBias[3] = {0,0,0};
float gravitySum[3] = {0,0,0};
float q0 = 1.0f, q1 = 0.0f, q2 = 0.0f, q3 = 0.0f;
uint32_t lastFusionMs = 0;
float bodyRates[3] = {0,0,0};


// Slow, mode-0 software SPI is deliberate for the bench test.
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
  // BMI088 accelerometer requires one additional dummy byte; gyro does not.
  if (cs == IMU_ACC_CS) imuTransfer(0);
  for (uint8_t i = 0; i < len; i++) data[i] = imuTransfer(0);
  digitalWrite(cs, HIGH);
  delayMicroseconds(5);
}

uint8_t imuReg(uint8_t cs, uint8_t reg) {
  uint8_t v;
  imuRead(cs, reg, &v, 1);
  return v;
}

void imuWrite(uint8_t cs, uint8_t reg, uint8_t val) {
  digitalWrite(cs, LOW);
  delayMicroseconds(5);
  imuTransfer(reg & 0x7F);
  imuTransfer(val);
  digitalWrite(cs, HIGH);
  delay(5); // also covers the suspend-mode inter-write delay
}

bool readIDsWithRetry() {
  for (uint8_t attempt = 0; attempt < 3; ++attempt) {
    accId = imuReg(IMU_ACC_CS, 0);
    gyrId = imuReg(IMU_GYR_CS, 0);
    if (accId == 0x1E && gyrId == 0x0F) return true;
    ++spiRetryCount;
    digitalWrite(IMU_ACC_CS, HIGH);
    digitalWrite(IMU_GYR_CS, HIGH);
    digitalWrite(IMU_SCK, LOW);
    delayMicroseconds(200);
  }
  return false;
}

bool imuConfigValid() {
  return imuReg(IMU_ACC_CS, 0x7D) == 0x04 &&
         (imuReg(IMU_ACC_CS, 0x41) & 0x03) == 0x01 &&
         (imuReg(IMU_GYR_CS, 0x0F) & 0x07) == 0x01;
}

bool beginIMU() {
  pinMode(IMU_ACC_CS, OUTPUT);
  digitalWrite(IMU_ACC_CS, HIGH);
  pinMode(IMU_GYR_CS, OUTPUT);
  digitalWrite(IMU_GYR_CS, HIGH);
  pinMode(IMU_SCK, OUTPUT);
  digitalWrite(IMU_SCK, LOW);
  pinMode(IMU_MOSI, OUTPUT);
  digitalWrite(IMU_MOSI, LOW);
  pinMode(IMU_MISO, INPUT);
  delay(50);
  (void)imuReg(IMU_ACC_CS, 0); // switches accelerometer into SPI mode
  delay(10);
  if (!readIDsWithRetry()) return false;

  imuWrite(IMU_ACC_CS, 0x7C, 0x00); // active power mode
  imuWrite(IMU_ACC_CS, 0x7D, 0x04); // enable accelerometer
  delay(50);
  imuWrite(IMU_ACC_CS, 0x40, 0xA8); // normal bandwidth, 100 Hz
  imuWrite(IMU_ACC_CS, 0x41, 0x01); // +/-6 g
  imuWrite(IMU_GYR_CS, 0x11, 0x00); // normal mode
  delay(30);
  imuWrite(IMU_GYR_CS, 0x0F, 0x01); // +/-1000 degrees/sec
  imuWrite(IMU_GYR_CS, 0x10, 0x07); // 100 Hz ODR
  delay(100);

  return imuConfigValid();
}

int16_t readLE16(const uint8_t *b) {
  return (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
}

void putI16(uint8_t *p, int16_t v) {
  uint16_t u = (uint16_t)v;
  p[0] = (uint8_t)u;
  p[1] = (uint8_t)(u >> 8);
}


// MAVLink 1 CRC-16/MCRF4XX (X.25 accumulator).
void crcAdd(uint16_t &crc, uint8_t b) {
  uint8_t tmp = b ^ (uint8_t)crc;
  tmp ^= (uint8_t)(tmp << 4);
  crc = (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8)
                 ^ ((uint16_t)tmp << 3) ^ ((uint16_t)tmp >> 4));
}

void putU32(uint8_t *p, uint32_t v) {
  for (uint8_t i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i));
}

void putFloat(uint8_t *p, float value) {
  uint32_t raw;
  static_assert(sizeof(float) == 4, "MAVLink requires 32-bit float");
  memcpy(&raw, &value, 4);
  putU32(p, raw);
}

void sendFrame(uint8_t msgId, uint8_t crcExtra,
               const uint8_t *payload, uint8_t len) {
  uint8_t header[5] = {len, sequenceNumber++, SYS_ID, COMP_ID, msgId};
  uint16_t crc = 0xFFFF;
  Serial.write((uint8_t)0xFE);
  for (uint8_t i = 0; i < 5; i++) {
    crcAdd(crc, header[i]);
    Serial.write(header[i]);
  }
  for (uint8_t i = 0; i < len; i++) {
    crcAdd(crc, payload[i]);
    Serial.write(payload[i]);
  }
  crcAdd(crc, crcExtra);
  Serial.write((uint8_t)(crc & 0xFF));
  Serial.write((uint8_t)(crc >> 8));
}

void sendHeartbeat() {
  uint8_t payload[9] = {0};
  payload[4] = 18; // MAV_TYPE_ONBOARD_CONTROLLER
  payload[5] = 8;  // MAV_AUTOPILOT_INVALID: telemetry peripheral only
  payload[6] = 0;  // Not armed.
  payload[7] = (!sensorOK || !imuOK) ? 5 :
               (!attitudeReady ? 2 : (haveReading ? 3 : 1)); // critical/calibrating/standby/boot
  payload[8] = 3;  // MAVLink heartbeat version
  sendFrame(0, 50, payload, sizeof(payload));
}

void sendPressure(uint32_t ms, float pressure, float temp) {
  uint8_t payload[14] = {0};
  putU32(payload, ms);
  putFloat(payload + 4, pressure); // hPa
  putFloat(payload + 8, 0.0f);     // unavailable differential pressure
  int16_t cdeg = (int16_t)roundf(temp * 100.0f);
  payload[12] = (uint8_t)((uint16_t)cdeg & 0xFF);
  payload[13] = (uint8_t)((uint16_t)cdeg >> 8);
  sendFrame(29, 115, payload, sizeof(payload));
}

void sendStatus(const char *message, uint8_t severity) {
  uint8_t payload[51] = {0};
  payload[0] = severity;
  for (uint8_t i = 0; i < 50 && message[i]; i++) payload[i+1] = message[i];
  sendFrame(253, 83, payload, sizeof(payload));
}

void reportStatus() {
  if (!imuOK) {
    char msg[] = "BMI088 not ready: ACC=0x00 GYR=0x00";
    const char hex[] = "0123456789ABCDEF";
    char *a = strstr(msg, "ACC=0x") + 6;
    char *g = strstr(msg, "GYR=0x") + 6;
    a[0] = hex[accId >> 4]; a[1] = hex[accId & 15];
    g[0] = hex[gyrId >> 4]; g[1] = hex[gyrId & 15];
    sendStatus(msg, 4);
  } else if (!sensorOK) {
    sendStatus("DPS310 not detected", 4);
  } else {
    sendStatus(!attitudeReady ? "Hold IMU stationary for gyro calibration" :
               (altitudeOK ? "Attitude + pressure telemetry OK" :
               "Attitude OK; pressure baseline calibrating"), 6);
  }
}

// Initialize roll/pitch from gravity direction; startup yaw is defined as zero.
void initAttitude(float gx, float gy, float gz) {
  float roll = atan2f(gy, gz);
  float pitch = atan2f(-gx, sqrtf(gy*gy + gz*gz));
  float cr = cosf(roll * 0.5f), sr = sinf(roll * 0.5f);
  float cp = cosf(pitch * 0.5f), sp = sinf(pitch * 0.5f);
  q0 = cr*cp; q1 = sr*cp; q2 = cr*sp; q3 = -sr*sp;
}

void clearGyroCalibration() {
  gyroCalCount = 0;
  for (uint8_t i=0;i<3;i++) {
    gyroBias[i] = 0;
    gravitySum[i] = 0;
  }
}

// Gravity-aided quaternion complementary filter (Mahony-style proportional correction).
// Inputs: body specific force in g, body angular velocity in rad/s.
bool updateAttitude(uint32_t ms, const float a[3], const float w[3]) {
  const float an = sqrtf(a[0]*a[0]+a[1]*a[1]+a[2]*a[2]);
  const float wn = sqrtf(w[0]*w[0]+w[1]*w[1]+w[2]*w[2]);
  if (!isfinite(an) || !isfinite(wn) || an < 0.01f) return false;
  if (!attitudeReady) {
    // Require approximately 1g and low angular rates before averaging bias.
    if (an < 0.90f || an > 1.10f || wn > 5.0f*DEG_TO_RAD_F) {
      clearGyroCalibration();
      return false;
    }
    // Reject movement between calibration samples (about 3 deg gravity shift).
    if (gyroCalCount > 0) {
      float gn = sqrtf(gravitySum[0]*gravitySum[0] +
                       gravitySum[1]*gravitySum[1] +
                       gravitySum[2]*gravitySum[2]);
      float dot = -(a[0]*gravitySum[0]+a[1]*gravitySum[1]+a[2]*gravitySum[2])/(an*gn);
      if (dot < 0.9986f) { clearGyroCalibration(); return false; }
    }
    for (uint8_t i=0;i<3;i++) {
      gyroBias[i] += w[i];
      gravitySum[i] -= a[i]/an;
    }
    if (++gyroCalCount < GYRO_CAL_SAMPLES) return false;
    for (uint8_t i=0;i<3;i++) {
      gyroBias[i] /= (float)GYRO_CAL_SAMPLES;
      bodyRates[i] = w[i]-gyroBias[i];
    }
    initAttitude(gravitySum[0],gravitySum[1],gravitySum[2]);
    lastFusionMs = ms;
    attitudeReady = true;
    sendStatus("Attitude ready; yaw relative to calibration", 6);
    return true;
  }

  float dt = (float)(ms-lastFusionMs)*0.001f;
  lastFusionMs = ms;
  if (dt <= 0.0f || dt > 0.2f) return false; // do not integrate stale time intervals

  for (uint8_t i=0;i<3;i++) bodyRates[i] = w[i]-gyroBias[i];
  float wx=bodyRates[0], wy=bodyRates[1], wz=bodyRates[2];

  // Reject gravity correction when specific force deviates too far from 1g.
  if (an >= 0.85f && an <= 1.15f) {
    float mx=-a[0]/an, my=-a[1]/an, mz=-a[2]/an;
    // Predicted unit down vector in body coordinates, R(q)^T * [0,0,1].
    float vx=2.0f*(q1*q3-q0*q2);
    float vy=2.0f*(q0*q1+q2*q3);
    float vz=q0*q0-q1*q1-q2*q2+q3*q3;
    wx += GRAVITY_GAIN*(my*vz-mz*vy);
    wy += GRAVITY_GAIN*(mz*vx-mx*vz);
    wz += GRAVITY_GAIN*(mx*vy-my*vx);
  }

  // Quaternion kinematic integration with measured timestep.
  float half=0.5f*dt;
  float nw=q0+half*(-q1*wx-q2*wy-q3*wz);
  float nx=q1+half*( q0*wx+q2*wz-q3*wy);
  float ny=q2+half*( q0*wy-q1*wz+q3*wx);
  float nz=q3+half*( q0*wz+q1*wy-q2*wx);
  float norm=sqrtf(nw*nw+nx*nx+ny*ny+nz*nz);
  if (!isfinite(norm) || norm < 0.001f) {
    attitudeReady=false;
    clearGyroCalibration();
    return false;
  }
  q0=nw/norm; q1=nx/norm; q2=ny/norm; q3=nz/norm;
  return true;
}

void getEuler(float &roll, float &pitch, float &yaw) {
  roll = atan2f(2.0f*(q0*q1+q2*q3), 1.0f-2.0f*(q1*q1+q2*q2));
  float s = 2.0f*(q0*q2-q3*q1);
  if (s>1.0f) s=1.0f;
  if (s<-1.0f) s=-1.0f;
  pitch = asinf(s);
  yaw = atan2f(2.0f*(q0*q3+q1*q2), 1.0f-2.0f*(q2*q2+q3*q3));
}

void sendAttitude(uint32_t ms) {
  float roll,pitch,yaw;
  getEuler(roll,pitch,yaw);
  uint8_t payload[28]={0};
  putU32(payload,ms);
  putFloat(payload+4,roll);
  putFloat(payload+8,pitch);
  putFloat(payload+12,yaw);
  for (uint8_t i=0;i<3;i++) putFloat(payload+16+4*i,bodyRates[i]);
  sendFrame(30,39,payload,sizeof(payload));
}

void resetAttitudeEstimator() {
  attitudeReady = false;
  clearGyroCalibration();
  q0=1.0f; q1=q2=q3=0.0f;
  lastFusionMs=0;
}

void markIMUFault() {
  imuOK = false;
  resetAttitudeEstimator();
  lastIMURetry = millis();
  sendHeartbeat(); // immediately expose real failure to Mission Planner
  reportStatus();
  lastHeartbeat = millis();
  lastStatus = millis();
}

void reportTransient(uint32_t ms) {
  if (lastRetryWarning == 0 || ms-lastRetryWarning >= 5000) {
    lastRetryWarning = ms;
    sendStatus("BMI088 SPI retry occurred; check wiring", 4);
  }
}

void sendIMU(uint32_t ms) {
  // Retry a short glitch; do not transmit data from a failed transaction.
  uint32_t before = spiRetryCount;
  if (!readIDsWithRetry()) { markIMUFault(); return; }
  bool retried = spiRetryCount != before;
  if (retried) reportTransient(ms);
  if (retried || ms-lastConfigCheck >= 1000) {
    lastConfigCheck = ms;
    if (!imuConfigValid()) {
      sendStatus("BMI088 config changed; restarting sensor", 4);
      markIMUFault();
      return;
    }
  }
  uint8_t aa[6], gg[6];
  imuRead(IMU_ACC_CS, 0x12, aa, 6);
  imuRead(IMU_GYR_CS, 0x02, gg, 6);
  before = spiRetryCount;
  if (!readIDsWithRetry()) { markIMUFault(); return; }
  if (spiRetryCount != before) {
    // A dropout may have occurred during the burst. Discard that sample.
    reportTransient(ms);
    resetAttitudeEstimator();
    return;
  }
  bool allFF = true;
  for (uint8_t i=0;i<6;i++) if (aa[i]!=0xFF || gg[i]!=0xFF) allFF=false;
  if (allFF) {
    sendStatus("BMI088 data burst invalid", 4);
    markIMUFault();
    return;
  }
  uint8_t payload[22] = {0};
  float bodyAcc[3], bodyGyro[3];
  putU32(payload, ms);
  for (uint8_t i = 0; i < 3; i++) {
    float a = (float)readLE16(aa + 2*i) * (1000.0f / 5460.0f);
    float g = (float)readLE16(gg + 2*i) * (1000.0f / 32.768f) *
              (3.14159265358979323846f / 180.0f);
    putI16(payload + 4 + 2*i, (int16_t)roundf(a)); // milli-g
    putI16(payload + 10 + 2*i, (int16_t)roundf(g)); // millirad/s
    // Proper rotation FLU -> FRD for the assumed chip-side-up mounting.
    const float sign = (i==0) ? 1.0f : -1.0f;
    bodyAcc[i] = sign*a/1000.0f;
    bodyGyro[i] = sign*g/1000.0f;
  }
  // Magnetometer fields = 0 because there is no compass installed.
  // Axis convention here is sensor native, not yet remapped to body FRD.
  sendFrame(26, 170, payload, sizeof(payload));
  if (updateAttitude(ms, bodyAcc, bodyGyro)) sendAttitude(ms);
}

void sendAltitude(uint32_t ms, float h) {
  uint8_t payload[32] = {0};
  uint64_t us = (uint64_t)ms * 1000ULL;
  putU32(payload, (uint32_t)us);
  putU32(payload + 4, (uint32_t)(us >> 32));
  putFloat(payload + 8, h);       // monotonic barometric estimate
  putFloat(payload + 12, NAN);    // AMSL unknown
  putFloat(payload + 16, h);      // local origin = startup reference
  putFloat(payload + 20, h);      // altitude relative to startup
  putFloat(payload + 24, NAN);    // terrain unknown
  putFloat(payload + 28, -1001.0f); // bottom clearance unknown
  sendFrame(141, 47, payload, sizeof(payload));

  // Mission Planner Quick panel: bench-only relative barometric altitude.
  // Preserve standard ALTITUDE telemetry and do not fabricate GPS/MSL data.
  uint8_t named[18] = {0};
  putU32(named, ms);
  putFloat(named + 4, h);
  memcpy(named + 8, "BaroAlt_m", 9);
  sendFrame(251, 170, named, sizeof(named));
}

void updateAltitude(uint32_t now, float p) {
  if (!altitudeOK) {
    if (now - pressureStart < 10000) return;
    calSum += p;
    calCount++;
    if (p < calMin) calMin = p;
    if (p > calMax) calMax = p;
    if (calCount < 32) return;
    if (calMax - calMin > 0.15f) {
      calSum = 0; calCount = 0; calMin = 1200; calMax = 300;
      sendStatus("Pressure baseline unstable; keep still", 4);
      return;
    }
    pRef = calSum / calCount;
    pFiltered = pRef;
    altitudeOK = true;
    sendStatus("Relative altitude reference set", 6);
  }
  pFiltered += 0.20f * (p - pFiltered);
  float h = 44330.0f * (1.0f - powf(pFiltered / pRef, 0.1903f));
  sendAltitude(now, h);
}

void setup() {
  Serial.begin(BAUD);
  sensorOK = dps.begin_I2C(0x77, &Wire);
  if (sensorOK) {
    dps.configurePressure(DPS310_8HZ, DPS310_8SAMPLES);
    dps.configureTemperature(DPS310_8HZ, DPS310_8SAMPLES);
  }
  imuOK = beginIMU();
  lastIMURetry = millis();
  sendHeartbeat();
  reportStatus();
  lastHeartbeat = millis();
  lastPressure = millis();
  lastIMU = millis();
  lastStatus = millis();
  pressureStart = millis();
}

void loop() {
  // Discard incoming GCS packets. No commands are acted upon.
  for (uint8_t i = 0; i < 64 && Serial.available() > 0; i++) {
    Serial.read();
  }

  uint32_t now = millis();
  if (now - lastHeartbeat >= 1000) {
    lastHeartbeat = now;
    sendHeartbeat();
  }

  if (!imuOK && now-lastIMURetry >= IMU_RETRY_INTERVAL_MS) {
    // Bench-only automatic reinitialization. No motor outputs are enabled.
    lastIMURetry = now;
    if (beginIMU()) {
      resetAttitudeEstimator();
      imuOK = true;
      lastIMU = millis();
      sendStatus("BMI088 recovered; keep still to recalibrate", 5);
      sendHeartbeat(); // remains calibrating until fresh bias estimate
      lastHeartbeat = millis();
    } else {
      reportStatus();
      lastStatus = millis();
    }
    now = millis();
  }

  if (imuOK && now - lastIMU >= 50) {
    lastIMU = now;
    sendIMU(now);
  }
  if (now - lastStatus >= 5000) {
    lastStatus = now;
    reportStatus();
  }
  if (!sensorOK || now - lastPressure < 200) return;
  if (!dps.pressureAvailable() || !dps.temperatureAvailable()) return;
  lastPressure = now;
  sensors_event_t tempEvent, pressureEvent;
  if (!dps.getEvents(&tempEvent, &pressureEvent)) {
    haveReading = false;
    return;
  }
  float p = pressureEvent.pressure;
  float t = tempEvent.temperature;
  if (!(p >= 300.0f && p <= 1200.0f) ||
      !isfinite(t) || t < -100.0f || t > 150.0f) {
    haveReading = false;
    return;
  }
  haveReading = true;
  sendPressure(now, p, t);
  updateAltitude(now, p);
}
