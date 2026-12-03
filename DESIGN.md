# DESIGN.md — OxideSim

OxideSim uses the design of OxideGroundControl. Its `DESIGN.md` is the source of the interface values: direction,
fonts, type scale, colour roles, spacing, radii, components and copy. `src/theme.rs` is a copy of its `theme.rs`.
When a value changes there, change it here too.

The text follows ASD-STE100 (Simplified Technical English).

## Values that only OxideSim uses

The 3D scene is the same in both themes, as the map in OxideGroundControl.

| Role | Token | Value | Usage |
| --- | --- | --- | --- |
| sky | `SCENE_SKY` | #A9B0A8 | Background of the scene |
| ground | `SCENE_GROUND` | #55613F (olive, dark tint) | Ground plane |
| grid | `SCENE_GRID` | #F7EDDC (cream) at 15 % | 10 m grid. At 40 % and 70 %: altitude lines, start heading |
| airframe | `SCENE_AIRFRAME` | #2A2A23 (charcoal) | Vehicle body and arms |
| rotor | `SCENE_ROTOR` | #4E4C41 | Propeller discs |
| nose | `SCENE_NOSE` | #B34C2A (rust) | Front of the vehicle |
| start ring | `SCENE_PUCK` | #F7EDDC at 60 % | Start position of a vehicle |
| selected start ring | `SCENE_PUCK_SELECTED` | #B34C2A at 90 % | Start position and heading handle of the selected vehicle |
| route | `SCENE_ROUTE` | #F29C72 (`command`, dark) | Mission route and waypoint circles |
| home | `SCENE_GRID` | #F7EDDC | Home position: circle with a cross |
| paths | `SCENE_PATHS` | command, caution, engaged, text, muted (dark values) | Flown path, one colour for each vehicle in sequence |

Rust shows what the user commands, as in OxideGroundControl: the selected vehicle, its heading handle, Start.

## Layout

- The 3D scene fills the window. The top bar is docked at the top edge.
- Vehicles on the left and the inspector on the right, both 320 wide. Messages at the bottom left (460 × 180).
- Settings: one centred panel, 560 wide. The scene behind it is dimmed.
- A label chip with the system ID is above each vehicle. Its frame is `command` when the vehicle is selected.
- The map attribution is at the bottom right, in a surface frame, in the caption style.
- Far from the camera, the models, the rings and the markers grow, so that they keep their size on the screen.
- The minimum window is 1024 × 640.
