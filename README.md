# OxideSim

OxideSim simulates vehicles for [OxideGroundControl](https://github.com/Reutertu3/oxidegroundcontrol) and other
MAVLink ground stations. A scenario file sets where the vehicles start and what they run:

- **sitl**: the real flight firmware in software-in-the-loop mode. At this time, ArduCopter with the SITL
  multicopter physics and a Holybro X500 frame model.
- **lite**: a protocol-level vehicle without a flight model. It answers parameters, missions, commands and
  calibrations, and it flies straight lines. It starts at once and needs no firmware.

## Use

```sh
cargo run --release -- run                              # 3 ArduCopter X500 in Dortmund, to UDP 14550
cargo run --release -- run scenarios/dortmund-x500.toml
```

Then start the ground station. It receives the vehicles on UDP port 14550. Push Ctrl+C to stop all vehicles.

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
- A 3D view.
- Download of firmware builds, and a package with OxideGroundControl.

## Licence

Apache 2.0 or GPL v3, at your option. Refer to [COPYING.md](COPYING.md).
