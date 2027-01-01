// Telemetry-only bench test: ARIES v3 + DPS310 -> Mission Planner.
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
  payload[7] = sensorOK ? (haveReading ? 3 : 1) : 5; // standby / boot / critical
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

void setup() {
  Serial.begin(BAUD);
  sensorOK = dps.begin_I2C(0x77, &Wire);
  if (sensorOK) {
    dps.configurePressure(DPS310_8HZ, DPS310_8SAMPLES);
    dps.configureTemperature(DPS310_8HZ, DPS310_8SAMPLES);
  }
  sendHeartbeat();
  lastHeartbeat = millis();
  lastPressure = millis();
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
}
