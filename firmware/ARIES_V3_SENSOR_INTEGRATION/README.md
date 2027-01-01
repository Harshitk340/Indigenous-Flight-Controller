# ARIES V3 Combined Sensor Bench Integration

This experimental bench sketch integrates the existing ARIES V3 sensor tests:

- BMI088 accelerometer + gyroscope using software SPI.
- DPS310 barometer on I2C0.
- HMC5883L-compatible compass on the same I2C0 bus.
- GPS receiver using UART2 NMEA input.

## Safety and scope

This is **sensor bench telemetry only**. It does not implement a flight controller, motor outputs, arming, navigation, stabilization, or failsafe behavior. Remove propellers and disconnect propulsion during testing.

The compass output is deliberately marked **provisional**: it is raw XY-plane angle, not calibrated, not tilt-compensated, and not aligned to true north. Do not use it for flight navigation.

## Wiring

| Device signal | ARIES V3 |
|---|---|
| BMI088 SCK | GPIO25 |
| BMI088 SDI / MOSI | GPIO26 |
| BMI088 SDO / MISO | GPIO27 |
| BMI088 accelerometer CSB1 | GPIO28 |
| BMI088 gyro CSB2 | GPIO29 |
| DPS310 VIN | 3.3V |
| DPS310 GND | GND |
| DPS310 SCK | SCL0 |
| DPS310 SDI | SDA0 |
| GPS puck red VCC | 5V (module power input as confirmed for this puck) |
| GPS puck black GND | GND |
| GPS puck green GPS TX | UART2 RX2 |
| GPS puck yellow GPS RX | UART2 TX2 |
| GPS puck white compass SDA | SDA0 |
| GPS puck orange compass SCL | SCL0 |

The DPS310 and compass share I2C0. Do not connect the GPS puck's red 5V wire to the DPS310 VIN pin; the DPS310 remains on 3.3V.

**Electrical caution:** Confirm GPS UART TX and I2C signal levels are safe for the ARIES V3 I/O. A 5V supply rating does not establish 5V-tolerant signal pins. Use appropriate level shifting if required.

## Software

Install these Arduino libraries:
- Adafruit DPS310
- Adafruit BusIO
- Adafruit Unified Sensor

The GPS parser is implemented directly for NMEA GGA and RMC sentences; no GPS parsing library is required.

## Upload and test

1. Disconnect ESC signal wires / propulsion and remove all propellers.
2. Confirm the wiring and common ground with power off.
3. Select the ARIES V3 board and its correct COM port.
4. Open `ARIES_V3_SENSOR_INTEGRATION.ino`.
5. Compile and upload.
6. Open Serial Monitor at **115200 baud**.
7. Keep the board stationary while the DPS310 establishes its relative-altitude reference.
8. Test GPS outdoors with a clear sky view; allow time for a fix.
9. Rotate the compass only for observation. Do not interpret its provisional angle as a valid heading.

## Expected output

The Serial Monitor reports BMI088 acceleration and gyro values, DPS310 pressure / temperature / relative altitude, compass raw values / provisional XY angle, and GPS fix / coordinates / satellite count / speed.

## Current limitations

- No gyro bias calibration or fused attitude estimator in this integration sketch.
- No full compass hard-iron / soft-iron calibration or tilt compensation.
- No GPS course/heading fusion.
- No voltage/current monitor, buzzer, or persistent flight-data logging.
- No motor control or safety failsafe logic.
- Bench test only; not suitable for flight.
