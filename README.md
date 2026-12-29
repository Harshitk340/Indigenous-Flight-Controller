# Indigenous Flight Controller

Version-controlled workspace for the ARIES flight controller project.

## Development workflow

- `main`: reviewed baseline.
- `development`: shared working branch for firmware, sensor calibration, hardware resources, and documentation.

Always obtain the latest development branch before editing, commit changes with descriptive messages, and push without force. Review and test firmware on the bench before merging it to main.

This repository is public. Never commit API tokens, private keys, credentials, restricted project material, or personal information. Keep build outputs and local secrets outside Git.

Windows PC setup and the synchronization script are maintained on the development branch. The repository is the central source of truth; files stored outside the working directory are not monitored automatically.

## Firmware

The development branch contains standalone ARIES v3 sensor and MAVLink bench-test sketches. See the [firmware index](firmware/README.md) for the development sequence, dependencies, and limitations. These experiments are not flight-ready firmware.
