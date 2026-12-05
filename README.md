<p align="center"><img src="assets/icon.png" alt="OxideSim logo" width="128"></p>

# OxideSim

OxideSim simulates vehicles for [OxideGroundControl](https://github.com/Reutertu3/oxidegroundcontrol) and other
MAVLink ground stations. A scenario file sets where the vehicles start and what they run:

- **sitl**: the real flight firmware in software-in-the-loop mode. At this time, ArduCopter with the SITL
  multicopter physics and a Holybro X500 frame model.
- **lite**: a protocol-level vehicle without the firmware. It answers parameters, missions, commands and
  calibrations. It flies with limited acceleration at the speeds of its parameters, its modes do what the firmware
  does (for example RTL climbs to `RTL_ALT`, flies home and lands), its battery drains, and with RTCM corrections its
  GPS goes to RTK float and RTK fixed. It starts at once.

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

- **Top bar**: Open, Save and Save as for the scenario file. Undo and Redo. Start and Stop. The view buttons.
  **View**: what the scene shows (flown paths, missions and home, labels, grid, scale and position, messages), and
  Clear flown paths. Settings.
- **Vehicles** (left): the vehicles of the scenario. In Run mode, also the armed state, the mode and the
  altitude. Add puts a new vehicle at the centre of the view. Remove removes the selected vehicle.
- **Inspector** (right): the selected vehicle (system ID, backend, firmware, position, heading, parameter
  files). Without a selected vehicle: the scenario (home, ground altitude, heading, spacing, ground station,
  speed).
- **Messages** (bottom left): the messages of OxideSim and of the vehicles. **Collapse** shows only the last
  message. **Expand** shows all.
- **Scale and position** (bottom right): a scale bar for the centre of the view, and the latitude and longitude
  below the pointer.
- **Scene**: the vehicles, their start rings, their flown paths, their mission routes (rust) and their home
  positions (circle with a cross). Far from the camera, the vehicles and the rings become larger, so that they stay
  visible. The cursor tells what a press does: a hand to select, a move cursor for the selected vehicle, a grab
  cursor on its heading ring.

| Input | Action |
| --- | --- |
| Click a vehicle, its start circle or its label | Select it. A click does not move it. |
| Drag the selected vehicle | Move its start position |
| Drag the outer ring of the selected vehicle | Turn its start heading |
| Drag the ground (left or middle button) | Move the view |
| Drag with the right button | Turn the view |
| Mouse wheel | Zoom |
| F, T, Home | Focus on the selected vehicle, view from the top, reset the view |
| Ctrl+O, Ctrl+S, Ctrl+Shift+S | Open, Save, Save as |
| Ctrl+Z, Ctrl+Shift+Z (or Ctrl+Y) | Undo, Redo |
| P, M, L, G | Show or hide the flown paths, the missions and home, the labels, the grid |
| Delete, Escape | Remove the selected vehicle, clear the selection |

The changes also apply in Run mode: OxideSim restarts a vehicle at its new start position or with its new
configuration, and it starts and stops added and removed vehicles. A SITL vehicle needs approximately 40 s
before it can arm again.

When OxideSim finds no ArduCopter SITL binary, a SITL vehicle runs as a Lite vehicle. A message tells this. Select
the binary in Settings.

The vehicles send a copy of their MAVLink to the window: SITL vehicles on `serial1`, Lite vehicles on a second
UDP output. The ground station continues to receive the vehicles as usual.

When the scenario has unsaved changes, OxideSim asks before the window closes and before Open. The window title
shows the file name, with ● for unsaved changes.

## Map

Settings, Map: Off (the default), Satellite (Esri World Imagery) or Street (OpenStreetMap). OxideSim loads 13 × 13
tiles at zoom 17 around home (approximately 2.5 km × 2.5 km) and keeps them in `~/.cache/oxidesim/tiles`. It also
uses the satellite tiles in the offline store of OxideGroundControl. The terms of use of the tile servers apply:
[OpenStreetMap tile usage policy](https://operations.osmfoundation.org/policies/tiles/), [Esri terms of
use](https://www.esri.com/en-us/legal/terms/full-master-agreement).

## Parameters

Two ways load parameter files. Both read the ArduPilot format (`NAME VALUE` or `NAME,VALUE`) and the
QGroundControl export (`.params`). They ignore `SYSID_THISMAV` and `MAV_SYS_ID`: the system ID comes from the
scenario.

- **Parameter files** (inspector, also `params` in the scenario): OxideSim loads them at each start, after the
  frame defaults. A change restarts the vehicle.
- **Load into vehicle** (inspector, Run mode): OxideSim sends a file to the running vehicle (PARAM_SET) on the
  link of the window. The scenario does not change. A parameter is loaded when the vehicle sends its value back.
  OxideSim sends a parameter again after 1.5 s, three times at most, and then tells the parameters without an
  answer. A parameter that needs a reboot (for example `FRAME_CLASS`) has its effect only after the next start: put
  it into the parameter files.

## RTK and NTRIP

Inspector without a selected vehicle, **NTRIP caster**: in Run mode, OxideSim is an NTRIP caster (version 1 and
2) with a simulated RTK base station at home. In the scenario:

```toml
[ntrip]
port = 2101            # TCP port
mountpoint = "OXIDESIM"
```

Connect the NTRIP client of the ground station to the address of OxideSim, port 2101, mountpoint `OXIDESIM`, with
any user name and password. The ground station sends the corrections to the vehicles (GPS_RTCM_DATA). When the
ground station is on this computer (`gcs` is a loopback address), the caster accepts only local connections.
Else it accepts connections from the network.

Once per second, the caster sends RTCM 3.3: 1005 (base position, every 10 s), MSM4 of GPS, GLONASS, Galileo and
BeiDou (1074, 1084, 1094, 1124) and 1230 (every 10 s). The observations come from a simple sky model: a real GNSS
receiver cannot calculate a position from them. The height of the base is the ground altitude of the scenario,
without the geoid separation.

- **Lite vehicles**: with valid frames (CRC-24Q), the GPS goes to DGPS, after 2 s to RTK float and after 10 s to
  RTK fixed (14 mm). 5 s without corrections: 3D fix again.
- **SITL vehicles**: ArduPilot SITL does not use RTCM. Its simulated GPS stays at a 3D fix.

## Missions and home

Every 5 s, the window asks each vehicle for its mission and its home position, on the link of the window (not on
the link of the ground station). When the ground station uploads a mission at the same time, ArduPilot refuses only
the request of the window. Settings, Scene, Missions and home: show or hide them.

## Settings

Settings (theme, units, map, quality, ArduCopter binary, and the View menu) are in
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
