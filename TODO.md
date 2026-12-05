# TODO

This file gives the work that is not done, in the sequence of the plan. It also gives the tests that are
necessary.

The text follows ASD-STE100 (Simplified Technical English).

## Status

Phase 1 is complete (version 0.1.0): ArduCopter SITL and Lite vehicles from a scenario file. Version 0.2.0 adds
the NTRIP caster, RTK on Lite vehicles, parameter loading into running vehicles and the logo. ArduCopter SITL
(Copter-4.7.3) arms and takes off with the X500 frame model. The tests were done on Linux only.

## 1. Open points of phase 1

1. Make sure that the first CI run on GitHub passes (Linux, Windows, macOS). The run was in the queue for a long
   time. If it stays in the queue, make sure that GitHub Actions is on for the repository.
2. Fly a full mission with three SITL vehicles and OxideGroundControl. Make sure that the formation speed
   control of the ground station operates with real ArduCopter.
3. Compare the X500 frame model with real flight logs (hover throttle, maximum speed, battery time). Adjust
   `assets/ardupilot/x500.json` and `x500.parm`.
4. The SITL vehicles send only on `serial0`. Examine whether a second ground station or MAVProxy needs a second
   output (`--serial1`).
5. Make sure that the NTRIP caster operates with the NTRIP client of OxideGroundControl and of QGroundControl.
   The tests used a Python client and pyrtcm.
6. ArduPilot SITL ignores RTCM. Examine an RTK state for SITL vehicles (for example `SIM_GPS1_TYPE` 6, SBP,
   which always reports RTK fixed), or an RTK model in the physics engine of phase 3.
7. Real PX4 needs the parameter type in PARAM_SET (integers as bytes). "Load into vehicle" sends floats. Read the
   parameter list before the load when PX4 SITL is available.

## 2. PX4 SITL

1. Build PX4 SITL (`make px4_sitl`) in `~/.cache/oxidesim/src/px4`. Use the SIH model (simulation in hardware):
   it needs no Gazebo.
2. Add `src/px4.rs`: one PX4 process for each vehicle, the instance number, the system ID (`MAV_SYS_ID`), the home
   position (`PX4_HOME_LAT`, `PX4_HOME_LON`, `PX4_HOME_ALT`) and the MAVLink output to the ground station.
3. Write an X500 airframe for SIH with original values. Do not copy PX4 files that have only the GPL licence
   (PX4 has the BSD-3-Clause licence, but examine each file).
4. On Windows, PX4 SITL is not available. Use the Lite vehicle, or tell the user to use WSL.

## 3. Physics engine of OxideSim

1. Write a 6-DOF multicopter model in Rust (motors, propellers, battery, drag, wind).
2. Connect it to ArduPilot with the JSON interface (UDP 9002, `--model JSON`) and to PX4 with `simulator_mavlink`
   (TCP 4560, HIL_SENSOR, HIL_GPS, HIL_ACTUATOR_CONTROLS). Use lockstep.
3. Load the vehicle values from the scenario: mass, inertia, motors, propellers, battery.
4. Add sensor faults to the scenario: GPS loss, compass error, motor failure, low battery.

## 4. 3D view

The window is done: 3D scene, Edit and Run modes, vehicle list, inspector, messages, settings, editing of the
start positions with the mouse, map tiles, missions and home, the question about unsaved changes. Open points:

1. Make sure that the window operates on a Windows computer (the release exe) with Lite vehicles. CI builds and
   tests it, but nobody ran it.
2. Terrain: the ground is flat at the altitude of home.
3. On Wayland, the window shows the icon only when a desktop file `oxidesim.desktop` is installed (the AppImage
   has one). Examine whether winit gets the `xdg-toplevel-icon` protocol.
4. Make sure that the Windows exe shows the icon (`build.rs`, `winresource`). Nobody built it on Windows.
5. The file dialogs (rfd) stop the window until they close.

## 5. Firmware and package

1. Download firmware builds into `~/.cache/oxidesim`, with a pinned version for each OxideSim version. Make sure
   that the licence notes of COPYING.md are obeyed.
2. Add a command that builds the firmware (`oxidesim build ardupilot`).
3. Start OxideSim from OxideGroundControl. The ground station has no simulation of its own since 2ca921e4c.
4. Put a pinned OxideSim binary into the OxideGroundControl release packages.
5. The release workflow makes a Linux AppImage and a Windows portable exe. Make sure that the first release run
   passes. Add macOS and a CHANGELOG.md.
