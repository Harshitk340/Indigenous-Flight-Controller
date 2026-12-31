# ARIES V3 sensor wiring reference

This document records the connections reported and bench-tested on the current ARIES V3 build. Signal names below use the labels/functions reported for the board; do not infer physical header pin numbers from this table.

## 1. GPS puck: GPS receiver + HMC5883L compass

| GPS puck wire / signal | ARIES V3 connection | Purpose |
| --- | --- | --- |
| Black — GND | GND | Common ground |
| Green — GPS TX | UART2 RX2 | GPS data into ARIES |
| Yellow — GPS RX | UART2 TX2 | Optional GPS configuration/data from ARIES |
| Red — VCC | 5V | Module supply; module was confirmed by the owner to accept 5V |
| White — SDA | SDA0 | Compass I2C data |
| Orange — SCL | SCL0 | Compass I2C clock |

UART is crossed: GPS TX goes to board RX2, and GPS RX goes to board TX2. GPS receive-only testing requires GPS TX, common GND, and power; GPS RX is not required to receive NMEA data.

**Voltage caution:** A 5V power-input rating does not prove that the GPS UART TX or compass I2C pins are 5V tolerant. Confirm the module's signal-high voltage is safe for the ARIES V3 3.3V I/O. Use suitable level shifting if a signal can exceed the board's limit.

## 2. Shared I2C0 bus: DPS310 + HMC5883L

The DPS310 and the compass share the same two bus wires. Do not create a second I2C bus or disconnect the barometer just to connect the compass.

| ARIES V3 I2C0 signal | DPS310 connection | GPS puck compass connection |
| --- | --- | --- |
| SDA0 | SDI / SDA | White — SDA |
| SCL0 | SCK / SCL | Orange — SCL |
| 3.3V | VIN | Supplied through the GPS puck's red VCC lead as specified above |
| GND | GND | Black — GND |

The 3.3V and 5V rows are not a shared power rail: the DPS310 is powered from 3.3V, while the GPS puck is powered from its 5V input. Only SDA, SCL and GND are common. Do not connect the GPS red wire to the DPS310 VIN pin.

Observed I2C addresses:
- DPS310: `0x77`
- HMC5883L-compatible compass: `0x1E`; identity registers returned `0x48, 0x34, 0x33`.

The general-purpose scanner previously returned false acknowledgements across most addresses on this board setup. The direct HMC identity-register read at `0x1E` succeeded, and the existing DPS310 driver continued to use `0x77`.

## 3. BMI088 — software SPI

These are GPIO numbers, not connector pin numbers. Existing power and ground connections remain unchanged.

| BMI088 signal | ARIES V3 GPIO |
| --- | --- |
| SCK / clock (earlier pin table labelled SCL) | GPIO25 |
| SDI / MOSI | GPIO26 |
| SDO / MISO | GPIO27 |
| CSB1 — accelerometer chip select | GPIO28 |
| CSB2 — gyroscope chip select | GPIO29 |
| Power and GND | Existing verified connections; 3.3V logic |

Keep the BMI088 signals at 3.3V logic. Do not apply 5V to its signal pins.

## 4. Simplified connection diagram

```text
                         ARIES V3
                    +----------------+
 GPS puck red  -----| 5V             |
 GPS puck black ---| GND             |--- DPS310 GND
                    |                 |
 GPS puck green ---| UART2 RX2       |
 GPS puck yellow <-| UART2 TX2       |
                    |                 |
 GPS puck white ---| SDA0            |--- DPS310 SDI/SDA
 GPS puck orange --| SCL0            |--- DPS310 SCK/SCL
                    |                 |
 BMI088 SCK  ------| GPIO25          |
 BMI088 SDI  ------| GPIO26          |
 BMI088 SDO  <-----| GPIO27          |
 BMI088 CSB1 ------| GPIO28          |
 BMI088 CSB2 ------| GPIO29          |
                    +----------------+

GPS puck compass and DPS310 share I2C0.
GPS receiver data uses UART2.
BMI088 uses software SPI on GPIO25..GPIO29.
DPS310 VIN -> 3.3V. GPS puck VCC -> 5V.
```

## 5. Firmware and test settings

| Device | Test setting / address |
| --- | --- |
| GPS UART | UART2, 9600 baud observed; USB Serial Monitor 115200 baud |
| HMC5883L | I2C0, address `0x1E`; identity read successful |
| DPS310 | I2C0, address `0x77`; Adafruit DPS310 library |
| BMI088 | Software SPI, GPIO25–GPIO29 as listed above |

The GPS NMEA stream was observed with a valid fix: GGA fix quality 2, 3D mode, 8 satellites used, HDOP 1.42, and RMC status A. This is a recorded bench observation, not a guarantee of fix quality at every location.

## 6. Physical installation and safety

- Mount the GPS puck with a clear view of the sky and away from motors, ESCs, battery leads and high-current wiring.
- Mount the compass rigidly in its final position and record its orientation relative to the BMI088. Do not assume their X/Y/Z axes are aligned.
- Calibrate the compass in the final installed configuration, away from steel, magnets and current-carrying conductors.
- Check for I2C pull-up compatibility when two devices share the bus.
- Power off before changing any wiring.
- Keep propellers and propulsion disconnected during sensor bench tests.
- Sensor tests and telemetry sketches in this repository are not a validated flight-control or failsafe system.
