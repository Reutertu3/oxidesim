# Changelog

All important changes to OxideSim are in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). The version numbers follow
[Semantic Versioning](https://semver.org/). The text follows ASD-STE100 (Simplified Technical English).

## [0.1.0] - 2026-12-03

### Added

- **Vehicles:** ArduCopter SITL with a Holybro X500 frame model, and Lite vehicles (a MAVLink protocol model of
  ArduPilot or PX4 without a flight model). A TOML scenario file sets the vehicles and their start positions.
- **Window:** A 3D view of the scenario in the design of OxideGroundControl. Edit mode: add, remove, move and turn
  the vehicles with the mouse or in the inspector, then save the scenario. Run mode: the vehicles fly, with their
  paths, mission routes, home positions, armed state, mode and messages. Changes in Run mode restart only the
  changed vehicle.
- **Map:** Satellite or street map tiles on the ground (optional, Settings).
- **Settings:** Theme, units, map, scene, quality and the ArduCopter binary. When no ArduCopter binary is found,
  SITL vehicles run as Lite vehicles.
- **Headless:** `--headless` runs the vehicles without a window.
- **Release:** A Linux AppImage and a portable Windows exe for each version tag.

[0.1.0]: https://github.com/Reutertu3/oxidesim/releases/tag/v0.1.0
