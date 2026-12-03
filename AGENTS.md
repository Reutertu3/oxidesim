# AGENTS.md

Instructions for AI coding agents that work on OxideSim.

The text follows ASD-STE100 (Simplified Technical English).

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

## Commits

Use Conventional Commits: `feat`, `fix`, `perf`, `refactor`, `docs`, `style`, `test`, `build`, `ci`, `chore`.
