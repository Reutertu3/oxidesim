# Changelog

All important changes to OxideSim are in this file. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/). The version numbers follow
[Semantic Versioning](https://semver.org/). The text follows ASD-STE100 (Simplified Technical English).

## [0.2.1] - 2026-12-05

### Added

- **Window:** A View menu with the scene layers (keys P, M, L, G), Undo and Redo (Ctrl+Z, Ctrl+Shift+Z), a
  scale bar with the position below the pointer, and a messages panel that collapses. The cursor tells what a
  press does.

### Fixed

- A click on a vehicle moved it. Now a click selects the vehicle, and only a drag of the selected vehicle moves
  it. The vehicle does not jump to the pointer. A click in the start circle or near the vehicle is sufficient.
- egui reported "Double use of widget ID" for the labels of moving vehicles.
- A click on the number of a vehicle label did not select the vehicle.

## [0.2.0] - 2026-12-05

### Added

- **NTRIP:** An NTRIP caster (version 1 and 2) with a simulated RTK base station at home. It sends RTCM 3.3
  (1005, MSM4 of four GNSS, 1230). Lite vehicles go to RTK float and RTK fixed with the corrections.
- **Parameters:** "Load into vehicle" sends a parameter file to a running vehicle and reports the parameters
  without an answer. Parameter files can be QGroundControl exports. Lite vehicles also use the parameter files.
- **Lite:** Limited acceleration, tilt from the acceleration, speeds from the parameters, modes with their
  actions (RTL, Land, Auto/Mission, Takeoff, Hold), battery drain with a low battery warning and failsafe,
  automatic disarm on the ground, and correct time stamps and velocities.
- **Window:** The OxideSim logo as window, AppImage and exe icon. Ctrl+O, Ctrl+S, Ctrl+Shift+S. The window title
  shows the file and unsaved changes. OxideSim asks about unsaved changes before Open.

### Fixed

- Lite: a log request for log 0 caused a panic in debug builds.
- Lite: an empty mission upload (count 0) got no acknowledgement.
- Lite: a parameter read by name got no answer.
- Lite: mission commands that do not go to a place (for example DO_SET_SERVO) became waypoints at altitude 0.
- Lite: a mode change (for example to RTL or Land) did not change the flight.
- Lite: GPS_RAW_INT had no position; all telemetry had no time stamps.
- SITL: a QGroundControl parameter export was given to ArduPilot without conversion.
- SITL and Lite: `SYSID_THISMAV` in the parameter file of a real vehicle gave all vehicles the same ID.

### Changed

- Lite: position and attitude at 10 Hz, GPS, battery, RC and traffic at 2 Hz (before: all at 20 Hz).
- Lite: received RTCM frames are not written to the terminal.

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

[0.2.1]: https://github.com/Reutertu3/oxidesim/releases/tag/v0.2.1
[0.2.0]: https://github.com/Reutertu3/oxidesim/releases/tag/v0.2.0
[0.1.0]: https://github.com/Reutertu3/oxidesim/releases/tag/v0.1.0
