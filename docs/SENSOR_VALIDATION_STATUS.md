# Sensor validation status

Last updated: 2026-12-31

This file separates operator-reported bench observations from work that still needs verification. The repository is public; no precise GPS coordinates or personal location are stored here.

## Current bench status

| Subsystem | Recorded result | Status |
| --- | --- | --- |
| BMI088 | Existing software-SPI code reads accelerometer and gyroscope data; GPIO25–GPIO29 mapping is in the firmware source and wiring reference. | Bench readings previously observed |
| DPS310 | Existing I2C0 sketch reads pressure and temperature and estimates relative altitude from a local reference. | Working bench test |
| GPS receiver | UART2 raw NMEA stream received at 9600 baud. Later NMEA data showed GGA fix quality 2, GSA mode 3, 8 satellites used, HDOP 1.42 and RMC status A. | GPS fix acquired in reported test |
| HMC5883L-compatible compass | Direct identity read at I2C0 address 0x1E returned 0x48, 0x34, 0x33. Raw X/Y/Z data was stable while stationary. | Detection and raw readings working |
| Basic compass heading | Approximate heading output was observed after a provisional offset/direction correction and four-direction checks. | Preliminary only |
| 3-axis compass correction | A reported stationary sample set showed corrected X/Y/Z near 195, 8, 321 counts and field magnitude approximately 375.1–379.3 counts (about 1.1% spread). The screenshot's raw readings changed very little, so it verifies short-term stationary repeatability only; it does not validate calibration over a full 3D rotation. | Preliminary stationary check only |

## Wiring recorded

See [ARIES V3 sensor wiring reference](../hardware/ARIES_V3_SENSOR_WIRING.md) for the full GPS puck, shared I2C0, DPS310 and BMI088 pin tables.

## Next development sequence

1. Complete a 3D compass sweep: rotate the puck slowly through multiple orientations about all three axes, not only a flat tabletop circle. Capture the full calibration summary (min/max/span, offsets and per-axis scales) and corrected field magnitude at several different orientations.
2. Check whether corrected field magnitude remains reasonably consistent throughout the full 3D sweep. The current first-order min/max correction is only an initial approximation.
3. Install the GPS/compass puck rigidly in its final location on the airframe and record its axis orientation relative to the BMI088.
4. Re-check compass calibration in that installed location; motors, ESCs, battery wiring and the airframe can change the magnetic environment.
5. Verify compass heading against a reliable reference in several cardinal directions.
6. Only after axis mapping, installation and calibration are recorded, implement and bench-test tilt compensation using BMI088 roll/pitch and the magnetometer vector.
7. Integrate GPS position/velocity, barometric altitude, attitude and compass heading in a separate experimental navigation build. Preserve existing sensor-only and MAVLink bench-test sketches.

## Limitations

- The min/max plus per-axis scale method in the new sketch is a first-order 3D correction. It is not a full ellipsoid fit and does not correct cross-axis coupling.
- The reported field-magnitude range comes from a near-stationary screenshot, not a full rotation test. It must not be described as proof of 3D calibration quality.
- The current provisional compass heading is not a validated true-north heading. Magnetic declination, mounting yaw, axis mapping and tilt compensation are not yet finalized.
- The compass and BMI088 mounting relationship has not yet been measured. Do not assume their axes are aligned.
- The current GPS/compass and sensor sketches are bench tools, not flight-ready firmware. Do not use this state for autonomous navigation, arming or motor control.
- The GPS UART test and 3-axis compass calibration sketch have not been compiled with the user's installed VEGA Arduino core or hardware-tested as part of repository automation. Validate locally before use.
