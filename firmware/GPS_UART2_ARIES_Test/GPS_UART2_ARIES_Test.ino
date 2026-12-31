/*
  ARIES V3 - GPS UART2 NMEA bench test

  GPS harness wiring:
    GPS TX (green)  -> ARIES UART2 RX2
    GPS RX (yellow) -> ARIES UART2 TX2
    GND (black)     -> ARIES GND
    VCC (red)       -> ARIES 5V (module is specified by owner for 5V input)

  The compass inside the GPS puck shares I2C0:
    SDA (white)  -> ARIES SDA0
    SCL (orange) -> ARIES SCL0

  This sketch tests only the GPS UART stream.
  It does not read the compass.
  USB Serial Monitor: 115200 baud.
  GPS UART: 9600 baud (matches the observed working NMEA stream).
*/

#include <Arduino.h>

static const uint32_t USB_BAUD = 115200;
static const uint32_t GPS_BAUD = 9600;

void setup() {
  Serial.begin(USB_BAUD);
  delay(1000);

  Serial.println();
  Serial.println("ARIES V3 - GPS UART2 NMEA test");
  Serial.println("USB monitor: 115200 baud");
  Serial.println("GPS UART2: 9600 baud");
  Serial.println("Waiting for NMEA sentences...");

  Serial2.begin(GPS_BAUD);
}

void loop() {
  while (Serial2.available() > 0) {
    int value = Serial2.read();
    Serial.write((uint8_t)value);
  }
}
