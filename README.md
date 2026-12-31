# Indigenous Flight Controller

Version-controlled workspace for the ARIES v3 flight-controller development project.

## Repository workflow

- `main`: reviewed baseline.
- `development`: active branch for firmware experiments, sensor calibration, hardware resources and documentation.

Work on `development`, fetch before editing, preserve existing work, and push without force. Review and bench-test firmware before merging it into `main`.

This repository is public. Never commit API tokens, private keys, credentials, precise personal location data or restricted material. Keep build outputs and local secrets outside Git.

The Windows synchronization scripts are under [\.aries-sync](.aries-sync/README.md). They synchronize the dedicated local project working directory; files outside that directory are not monitored automatically.

## Current sensor development

The development branch contains standalone ARIES v3 bench-test firmware for the BMI088, DPS310, GPS UART2 receiver and HMC5883L-compatible compass. The GPS receiver produced a valid fix in a reported test, and the compass identity and raw magnetic readings were verified. Full 3-axis calibration, compass-to-IMU alignment and tilt-compensated heading are the next steps.

- [Firmware index and test sequence](firmware/README.md)
- [Hardware wiring reference](hardware/ARIES_V3_SENSOR_WIRING.md)
- [Sensor validation status and next steps](docs/SENSOR_VALIDATION_STATUS.md)

These experiments are not flight-ready firmware. Keep propulsion disconnected during sensor testing and do not use unvalidated navigation data for autonomous flight.
