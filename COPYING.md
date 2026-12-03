# Licence

OxideSim has two licences, the same as OxideGroundControl: **Apache 2.0** and **GPL v3**. You can select one of
the two licences.

- Apache License 2.0: [LICENSE-APACHE](LICENSE-APACHE), <https://www.apache.org/licenses/LICENSE-2.0>
- GNU General Public License v3: [LICENSE-GPL](LICENSE-GPL), <https://www.gnu.org/licenses/gpl-3.0.html>

## Contributions

A contribution must be compatible with the two licences. Use only original work, or code with the BSD-2-Clause,
BSD-3-Clause, MIT or Apache 2.0 licence. Do not use code that has only the GPL licence.

The files in `assets/ardupilot` are original work. Do not copy parameter files or frame models from the
ArduPilot repository into them: ArduPilot has only the GPL licence.

## Fonts and design

The B612 fonts in `assets/fonts` have the SIL Open Font License 1.1 (`assets/fonts/OFL.txt`). The design tokens in
`src/theme.rs` come from OxideGroundControl, which has the same licences.

## Programs that OxideSim starts

OxideSim starts the ArduPilot SITL as a separate program and does not contain ArduPilot code. ArduPilot has the
GPL v3 licence. A package that contains an ArduPilot binary must obey the GPL v3.
