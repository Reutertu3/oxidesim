# OxideSim

OxideSim simulates vehicles for [OxideGroundControl](https://github.com/Reutertu3/oxidegroundcontrol) and other
MAVLink ground stations. A scenario file sets where the vehicles start and what they run:

- **sitl**: the real flight firmware in software-in-the-loop mode. At this time, ArduCopter with the SITL
  multicopter physics and a Holybro X500 frame model.
- **lite**: a protocol-level vehicle without a flight model. It answers parameters, missions, commands and
  calibrations, and it flies straight lines. It starts at once and needs no firmware.

## Use

```sh
cargo run --release                                     # 3 ArduCopter X500 in Dortmund, to UDP 14550
cargo run --release -- scenarios/dortmund-x500.toml
cargo run --release -- --headless                       # no window
```

OxideSim opens a window with the scenario in 3D, in Edit mode. Push **Start** to start the vehicles, then start
the ground station. It receives the vehicles on UDP port 14550. **Stop** stops all vehicles. When you close the
window, all vehicles stop.

With `--headless`, OxideSim opens no window and starts the vehicles at once. Push Ctrl+C to stop them.

## Window

- **Top bar**: Open, Save and Save as for the scenario file. Start and Stop. The view buttons. Settings.
- **Vehicles** (left): the vehicles of the scenario. In Run mode, also the armed state, the mode and the
  altitude. Add puts a new vehicle at the centre of the view. Remove removes the selected vehicle.
- **Inspector** (right): the selected vehicle (system ID, backend, firmware, position, heading, parameter
  files). Without a selected vehicle: the scenario (home, ground altitude, heading, spacing, ground station,
  speed).
- **Messages** (bottom left): the messages of OxideSim and of the vehicles.
- **Scene**: the vehicles, their start rings, their flown paths, their mission routes (rust) and their home
  positions (circle with a cross). Far from the camera, the vehicles and the rings become larger, so that they stay
  visible.

| Input | Action |
| --- | --- |
| Click a vehicle or its label | Select it |
| Drag a vehicle or its start ring | Move its start position |
| Drag the outer ring of the selected vehicle | Turn its start heading |
| Drag the ground (left or middle button) | Move the view |
| Drag with the right button | Turn the view |
| Mouse wheel | Zoom |
| F, T, Home | Focus on the selected vehicle, view from the top, reset the view |
| Delete, Escape | Remove the selected vehicle, clear the selection |

The changes also apply in Run mode: OxideSim restarts a vehicle at its new start position or with its new
configuration, and it starts and stops added and removed vehicles. A SITL vehicle needs approximately 40 s
before it can arm again.

When OxideSim finds no ArduCopter SITL binary, a SITL vehicle runs as a Lite vehicle. A message tells this. Select
the binary in Settings.

The vehicles send a copy of their MAVLink to the window: SITL vehicles on `serial1`, Lite vehicles on a second
UDP output. The ground station continues to receive the vehicles as usual.

When the scenario has unsaved changes, OxideSim asks before the window closes.

## Map

Settings, Map: Off (the default), Satellite (Esri World Imagery) or Street (OpenStreetMap). OxideSim loads 13 × 13
tiles at zoom 17 around home (approximately 2.5 km × 2.5 km) and keeps them in `~/.cache/oxidesim/tiles`. It also
uses the satellite tiles in the offline store of OxideGroundControl. The terms of use of the tile servers apply:
[OpenStreetMap tile usage policy](https://operations.osmfoundation.org/policies/tiles/), [Esri terms of
use](https://www.esri.com/en-us/legal/terms/full-master-agreement).

## Missions and home

Every 5 s, the window asks each vehicle for its mission and its home position, on the link of the window (not on
the link of the ground station). When the ground station uploads a mission at the same time, ArduPilot refuses only
the request of the window. Settings, Scene, Missions and home: show or hide them.

## Settings

Settings (theme, units, map, paths, grid, labels, missions, quality, ArduCopter binary) are in
`~/.config/oxidesim/settings.toml` (Windows: `%APPDATA%\oxidesim\settings.toml`).

## Release packages

When a tag `v<version>` is pushed, the workflow `.github/workflows/release.yml` makes a GitHub release with:

- `oxidesim-v<version>-x86_64.AppImage` for Linux;
- `oxidesim-v<version>-windows-x86_64.exe` for Windows (a portable exe, no installation).

The tag must agree with the version in `Cargo.toml`:

```sh
git tag v0.2.0 && git push origin v0.2.0
```

Each SITL vehicle has a work directory in `~/.cache/oxidesim/run/<system ID>`, with its log `sitl.log`.

## Scenario

Refer to [scenarios/dortmund-x500.toml](scenarios/dortmund-x500.toml). The vehicles stand in a row to the right
of the heading, `spacing` metres apart. `offset = [forward, right]` sets one vehicle to a different position.
`params` loads parameter files after the frame defaults, for example the parameters of a real vehicle.

## ArduCopter SITL

OxideSim uses the first binary of this list:

1. the path in `OXIDESIM_ARDUCOPTER`;
2. `~/.cache/oxidesim/src/ardupilot/build/sitl/bin/arducopter`;
3. `arducopter` on the `PATH`.

To build the binary (Linux, about 15 minutes):

```sh
git clone --depth 1 --branch Copter-4.7.3 --recurse-submodules --shallow-submodules \
    https://github.com/ArduPilot/ardupilot ~/.cache/oxidesim/src/ardupilot
cd ~/.cache/oxidesim/src/ardupilot
Tools/environment_install/install-prereqs-ubuntu.sh -y   # or the packages of your distribution
./waf configure --board sitl && ./waf copter
```

## Plans

- PX4 SITL.
- A physics engine of OxideSim, connected to ArduPilot (JSON) and PX4 (HIL), for vehicles with real data.
- Download of firmware builds, and a package with OxideGroundControl.

## Licence

Apache 2.0 or GPL v3, at your option. Refer to [COPYING.md](COPYING.md).
