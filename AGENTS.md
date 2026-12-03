# AGENTS.md

Instructions for AI coding agents that work on OxideSim.

The text follows ASD-STE100 (Simplified Technical English).

## Before you change the code

Read [README.md](README.md) and [TODO.md](TODO.md).

## Rules

- Write all documentation in ASD-STE100 style.
- Format with `cargo fmt` (120 columns). Keep `cargo clippy --all-targets` free of warnings.
- Add a test for each scenario or protocol change.
- Write comments only for intent that the code cannot show.
- Do not use `unwrap` on data from a vehicle or a file.
- Obey [COPYING.md](COPYING.md): do not copy files from ArduPilot or PX4 into this repository.

## Build and test

```sh
cargo test && cargo clippy --all-targets
cargo run --release -- run      # needs an ArduCopter SITL binary, refer to README.md
```

To examine vehicles without a ground station window, send them to a test port (for example 14560, set `gcs` in a
copy of the scenario). Do not use port 14550 for tests: the ground station of the user listens there.

## Layout

- `src/main.rs`: the command line, the start of the vehicles, the stop on Ctrl+C.
- `src/scenario.rs`: the TOML scenario and the start positions.
- `src/ardupilot.rs`: the ArduCopter SITL processes and their work directories.
- `src/lite.rs`: the Lite vehicle (a MAVLink protocol model without physics).
- `assets/ardupilot`: the X500 frame model and the defaults. The binary contains them.

## Facts about ArduPilot SITL

- SITL opens files only below its work directory. An absolute path does not work. Thus, OxideSim copies the
  frame model and all parameter files into `~/.cache/oxidesim/run/<system ID>`.
- `--model x:x500.json` loads a frame model. Lines with `#` are comments. The keys are in
  `libraries/SITL/SIM_Frame.cpp` (`load_frame_params`).
- `--defaults a.parm,b.parm` loads the files in sequence. The last value wins.
- ArduPilot does not arm when an accelerometer offset is exactly zero. Thus, the defaults set 0.001.
- Instance `-I n` adds 10 × n to all ports. Each vehicle has its own instance.
- Arming is possible approximately 40 s after the start, when the EKF uses GPS.

## Commits

Use Conventional Commits: `feat`, `fix`, `perf`, `refactor`, `docs`, `style`, `test`, `build`, `ci`, `chore`.
Example: `feat(px4): start PX4 SITL with SIH`.
