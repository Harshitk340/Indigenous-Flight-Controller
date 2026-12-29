# ARIES v3 firmware — bench-test sketches

These are separate Arduino sketches, preserved in their original form. Open exactly one sketch at a time. They are experimental sensor/telemetry firmware, not a complete flight controller. They do not provide flight control, motor drive, arming, GPS navigation, or a validated safety system. Keep propulsion disconnected during bench testing.

## Sketches

| Sketch | Purpose |
| --- | --- |
| [DPS310_ARIES_Test](DPS310_ARIES_Test/DPS310_ARIES_Test.ino) | Initial pressure and temperature serial test; earlier version, may need the explicit I2C0 Wire instance for the VEGA core. |
| [DPS310_ARIES_Calibrated](DPS310_ARIES_Calibrated/DPS310_ARIES_Calibrated.ino) | Startup pressure reference, relative barometric altitude, explicit I2C0 and serial re-zero. |
| [ARIES_MAVLink_Pressure_Test](ARIES_MAVLink_Pressure_Test/ARIES_MAVLink_Pressure_Test.ino) | Pressure telemetry and heartbeat for Mission Planner. |
| [ARIES_Combined_MAVLink](ARIES_Combined_MAVLink/ARIES_Combined_MAVLink.ino) | Combined BMI088 and DPS310 telemetry. |
| [ARIES_Attitude_MAVLink](ARIES_Attitude_MAVLink/ARIES_Attitude_MAVLink.ino) | Estimated roll, pitch and relative yaw in addition to sensor telemetry. |
| [ARIES_Attitude_Recovery](ARIES_Attitude_Recovery/ARIES_Attitude_Recovery.ino) | Adds communication-fault reporting and BMI088 reinitialization for bench tests. |
| [ARIES_Attitude_BaroGauge](ARIES_Attitude_BaroGauge/ARIES_Attitude_BaroGauge.ino) | Most recent experimental sketch; adds the named relative-altitude telemetry field for the Mission Planner Quick panel. |

## Development environment

- Arduino IDE with the C-DAC VEGA ARIES boards package and the **ARIES v3** target.
- Adafruit DPS310, Adafruit BusIO and Adafruit Unified Sensor libraries.
- Serial connection at 115200 baud. Close the serial monitor before connecting Mission Planner or uploading.
- The integrated sketches use the existing project wiring assumptions: BMI088 software SPI on GPIO25 (SCK), GPIO26 (SDI), GPIO27 (SDO), GPIO28 (CSB1) and GPIO29 (CSB2), and DPS310 I2C0 at address 0x77. Check the board revision, actual pin labels, supply and logic voltages, and sensor mounting before use.

## Bench verification

The serial-only sketches print readable values; the MAVLink sketches send binary telemetry. For the integrated sketches, keep the sensors stationary during startup calibration, check the sensor status in Mission Planner's MAVLink Inspector, and confirm stable readings before moving the board. The altitude reference is local to startup; it does not represent GPS or mean-sea-level altitude. In the most recent sketch, try selecting the custom Quick panel field `MAV_BaroAlt_m` after calibration. The standard HUD altitude display may still be zero.

Earlier pressure and IMU telemetry were observed on the bench; hardware validation of the latest altitude-gauge revision remains pending. The code import has not been compiled or hardware-tested as part of this synchronization. Do not merge untested firmware into the reviewed baseline.

The duplicate uploaded pressure-test copy is omitted because it is identical to the retained sketch.
