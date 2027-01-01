// Telemetry-only bench test: ARIES v3 + BMI088 + DPS310 -> Mission Planner.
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
uint8_t accId = 0, gyrId = 0;
uint32_t lastIMU = 0, lastStatus = 0, pressureStart = 0;
uint16_t calCount = 0;
float calSum = 0, calMin = 1200, calMax = 300;
float pRef = 0, pFiltered = 0;
bool altitudeOK = false;

// Slow, mode-0 software SPI is deliberate for the bench test.
uint8_t imuTransfer(uint8_t out) {
  uint8_t in = 0;
  for (int bit = 7; bit >= 0; --bit) {
    digitalWrite(IMU_MOSI, (out >> bit) & 1);
    delayMicroseconds(3);
    digitalWrite(IMU_SCK, HIGH);
    delayMicroseconds(3);
    in = (uint8_t)((in << 1) | (digitalRead(IMU_MISO) ? 1 : 0));
    digitalWrite(IMU_SCK, LOW);
  }
  return in;
}

void imuRead(uint8_t cs, uint8_t reg, uint8_t *data, uint8_t len) {
  digitalWrite(cs, LOW);
  delayMicroseconds(3);
  imuTransfer(reg | 0x80);
  // BMI088 accelerometer requires one additional dummy byte; gyro does not.
  if (cs == IMU_ACC_CS) imuTransfer(0);
  for (uint8_t i = 0; i < len; i++) data[i] = imuTransfer(0);
  digitalWrite(cs, HIGH);
  delayMicroseconds(3);
}

uint8_t imuReg(uint8_t cs, uint8_t reg) {
  uint8_t v;
  imuRead(cs, reg, &v, 1);
  return v;
}

void imuWrite(uint8_t cs, uint8_t reg, uint8_t val) {
  digitalWrite(cs, LOW);
  delayMicroseconds(3);
  imuTransfer(reg & 0x7F);
  imuTransfer(val);
  digitalWrite(cs, HIGH);
  delay(5); // also covers the suspend-mode inter-write delay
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
  accId = imuReg(IMU_ACC_CS, 0);
  gyrId = imuReg(IMU_GYR_CS, 0);
  if (accId != 0x1E || gyrId != 0x0F) return false;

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

  return imuReg(IMU_ACC_CS, 0x7D) == 0x04 &&
         (imuReg(IMU_ACC_CS, 0x41) & 0x03) == 0x01 &&
         (imuReg(IMU_GYR_CS, 0x0F) & 0x07) == 0x01;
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
  payload[7] = (sensorOK && imuOK) ? (haveReading ? 3 : 1) : 5; // standby / boot / critical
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
    sendStatus(altitudeOK ? "BMI088 + DPS310 telemetry OK" :
               "BMI088 OK; pressure baseline warming/calibrating", 6);
  }
}

void sendIMU(uint32_t ms) {
  // Do not send fake IMU data if either chip is disconnected.
  accId = imuReg(IMU_ACC_CS, 0);
  gyrId = imuReg(IMU_GYR_CS, 0);
  if (accId != 0x1E || gyrId != 0x0F) {
    imuOK = false;
    return;
  }
  uint8_t aa[6], gg[6];
  imuRead(IMU_ACC_CS, 0x12, aa, 6);
  imuRead(IMU_GYR_CS, 0x02, gg, 6);
  uint8_t payload[22] = {0};
  putU32(payload, ms);
  for (uint8_t i = 0; i < 3; i++) {
    float a = (float)readLE16(aa + 2*i) * (1000.0f / 5460.0f);
    float g = (float)readLE16(gg + 2*i) * (1000.0f / 32.768f) *
              (3.14159265358979323846f / 180.0f);
    putI16(payload + 4 + 2*i, (int16_t)roundf(a)); // milli-g
    putI16(payload + 10 + 2*i, (int16_t)roundf(g)); // millirad/s
  }
  // Magnetometer fields = 0 because there is no compass installed.
  // Axis convention here is sensor native, not yet remapped to body FRD.
  sendFrame(26, 170, payload, sizeof(payload));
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
