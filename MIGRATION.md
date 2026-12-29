# Migration record

Every import here is a clean snapshot of the named commit, without the prototype's history. The prototype repositories
stay as they are until migration acceptance. All sources are project-owned and carry no licence file; they are Apache-2.0
here. No third-party code came with them.

In comments, names of people and references to the prototype's internal documents were removed; nothing else in an
imported file differs unless the section says so.

## 2026-12-29: `control/` from carla_ws

| Field | Content |
|---|---|
| Source | carla_ws, `main`, `4a5556c`, path `nina_control` |
| Moved | the library and its test; the code is unchanged |
| Changed | target `nina_control` -> `//control:control`. Namespace and include path keep the name `nina_control` |
| Used by the chair | `Trajectory`, `project`, `at_arc`, `wrap_pi`. The pedal model, `PurePursuit::steer` and the speed loop are the car's |

## 2026-12-29: `trajplan/` from the planner

| Field | Content |
|---|---|
| Source | the planner repository (`wayplan`), `main`, `08b041f`, path `trajplan`. This is the only planner version here; the wheelchair package used `566e656` before (see `wc/`) |
| Moved | lane map, reference, obstacles (`grid_limit`, `path_obstacles`, `apply_caution`), range tracker, and the tests of `grid_limit` and the tracker; the code is unchanged |
| Left behind | the optimal-control planner (`ocp.cc`, CasADi and IPOPT), the per-cycle `Planner` that needs it, `BehaviourRules` (road rules for a car), the TrajPlanner node, the benchmarks. Their declarations are cut from `trajplan.hh` |
| Traps | The defaults of `ObstacleParams` are a car's: a caller sets every size. `path_obstacles` still has a fixed rear overhang of 1.0 m and ignores boxes nearer than half of `ego_front`: it is for a car, the chair does not call it |
| Not used yet | `range_tracker` has no caller in this repository |

## 2026-12-29: `wc/`, the chair's logic without Theia, from chariot_ws

| Field | Content |
|---|---|
| Source | chariot_ws, `main`, `7a03231`, path `packages/wc/core` |
| Moved | `wc_core.hh` (`TrajGen`, `ChairPursuit`, `WcControl`, `Arbiter`), `wc_grid`, and both tests |
| Changed | No edge to chariot-vehicle: the link, drive and event names the arbiter needs are in `wc/mav_names.hh`, with the numbers of `system.mavlink` in chariot-contracts. The logic is unchanged |
| Known fault of the import | `wc_grid` was written for planner `566e656`. With `08b041f` it stops the chair behind the obstacle's near face (`wc_grid_test`: 12 checks fail). Both targets are `manual` until the commit that mends it |
