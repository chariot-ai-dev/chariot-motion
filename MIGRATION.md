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
| Mended after the import | `wc_grid` was written for planner `566e656`, which reported an obstacle 1.0 m short (a car's rear overhang). With `08b041f`, which does not, it stopped the chair 0.25 m past the near face (12 failed checks). The correction is gone. The chair's size is no longer in the code: the safety box comes from the generated `safety_limits.json`, and an obstacle inside the box but outside the chair's outline now stands the chair, where the planner had read it as the chair's own body. The separate near-zone guard is not needed any more |

## 2026-12-29: the nodes of `system.wc` from chariot_ws

| Field | Content |
|---|---|
| Source | chariot_ws, `main`, `7a03231`, path `packages/wc` (`system/wc`, `src/impl`) |
| Moved | `WcTraj`, `WcCtrl`, `WcArbiter`; the generated code is made new with the artheia of the locked Theia |
| Changed | No edge to chariot-vehicle. The grid's frame reader is chariot-spatial's `spr` instead of a copy; the version of the master lock (`683ae62`), whose later versions have another interface. A class value the reader does not know counts as its conservative class. The parameters `ego_front`, `ego_half_width` and `lat_margin` are gone: the size comes from the file in `limits_file`, and without a valid one a drive with the grid stop is refused |
| Left behind | the daemon's `main`, the rigs, the scripts and the SITL suites: compositions belong to the master |
| Not checked | the nodes were compiled, not run |
