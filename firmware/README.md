# ARIES v3 firmware — bench-test sketches

These are separate Arduino sketches. Open exactly one sketch at a time. They are experimental sensor/telemetry tools, not a complete flight controller. They do not provide validated flight control, motor drive, arming, GPS navigation or a complete safety system. Keep propulsion disconnected during bench testing.

## Sketches

| Sketch | Purpose |
| --- | --- |
| [DPS310_ARIES_Test](DPS310_ARIES_Test/DPS310_ARIES_Test.ino) | Initial pressure and temperature serial test; earlier version. |
| [DPS310_ARIES_Calibrated](DPS310_ARIES_Calibrated/DPS310_ARIES_Calibrated.ino) | Startup pressure reference, relative barometric altitude, explicit I2C0 and serial re-zero. |
| [ARIES_MAVLink_Pressure_Test](ARIES_MAVLink_Pressure_Test/ARIES_MAVLink_Pressure_Test.ino) | Pressure telemetry and heartbeat for Mission Planner. |
| [ARIES_Combined_MAVLink](ARIES_Combined_MAVLink/ARIES_Combined_MAVLink.ino) | Combined BMI088 and DPS310 telemetry. |
| [ARIES_Attitude_MAVLink](ARIES_Attitude_MAVLink/ARIES_Attitude_MAVLink.ino) | Estimated roll, pitch and relative yaw in addition to sensor telemetry. |
| [ARIES_Attitude_Recovery](ARIES_Attitude_Recovery/ARIES_Attitude_Recovery.ino) | Adds communication-fault reporting and BMI088 reinitialization for bench tests. |
| [ARIES_Attitude_BaroGauge](ARIES_Attitude_BaroGauge/ARIES_Attitude_BaroGauge.ino) | Experimental sketch with attitude, BMI088 recovery and relative-altitude telemetry. |
| [GPS_UART2_ARIES_Test](GPS_UART2_ARIES_Test/GPS_UART2_ARIES_Test.ino) | Raw GPS NMEA stream from UART2 to the USB Serial Monitor. Assumes the observed 9600-baud GPS stream. |
| [HMC5883L_ARIES_Calibration](HMC5883L_ARIES_Calibration/HMC5883L_ARIES_Calibration.ino) | 3-axis min/max compass calibration and first-order per-axis scale output. |

## Board and sensor wiring

See [ARIES V3 sensor wiring reference](../hardware/ARIES_V3_SENSOR_WIRING.md) for the complete GPS puck, shared I2C0, DPS310 and BMI088 wiring tables.

Recorded interfaces:
- BMI088 software SPI: GPIO25=SCK, GPIO26=SDI/MOSI, GPIO27=SDO/MISO, GPIO28=CSB1, GPIO29=CSB2.
- DPS310: I2C0, address 0x77, VIN=3.3V, GND=GND.
- GPS receiver: UART2 RX2/TX2, observed NMEA baud 9600.
- GPS puck compass: I2C0, address 0x1E, HMC5883L identity registers read as 0x48, 0x34, 0x33.
- DPS310 and compass share SDA0/SCL0. They do not require a second I2C bus.

## Development environment

- Arduino IDE with the C-DAC VEGA boards package and the **ARIES v3** target.
- DPS310 sketches: Adafruit DPS310, Adafruit BusIO and Adafruit Unified Sensor libraries.
- Serial monitor: 115200 baud unless a sketch states otherwise.
- The HMC5883L calibration sketch uses the Wire library only.
- Check the actual board revision, signal logic voltage, sensor supply, mounting and compass-to-IMU axis alignment before use.

## Bench test sequence

1. Run the GPS UART test and confirm NMEA sentences. A valid position requires a nonzero GGA fix quality and valid RMC status.
2. Run the HMC5883L calibration sketch with the puck away from magnetic interference. Rotate it through all orientations in 3D and record the printed offsets and scale factors.
3. Install the puck rigidly in its final location and verify its axis orientation relative to the BMI088.
4. Verify the compass against a reliable cardinal-direction reference. Current heading correction is provisional.
5. Proceed to a tilt-compensated heading implementation only after calibration and sensor-axis mapping are established.

## Limitations and safety

The altitude reference is local to startup; it is not GPS altitude or mean-sea-level altitude. The attitude sketch currently provides relative yaw without a validated compass reference. The new compass calibration sketch performs a first-order min/max correction, not a full ellipsoid fit. None of these sketches is flight-ready firmware.

Code added in the latest documentation/sensor update has not been compiled with the user's installed VEGA Arduino core or hardware-tested as part of the repository update. Validate locally before use. Keep propellers and propulsion disconnected during bench testing.
