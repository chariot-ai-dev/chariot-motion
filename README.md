# chariot-motion

Trajectory, tracking control and the chair application nodes.

| | |
|---|---|
| Boundary | L2 motion |
| Governing docs | [CH-DES-001-vehicle-and-motion-control](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-001-vehicle-and-motion-control.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | planner@08b041f (trajplan, TrajPlanner), carla_ws/nina_control, chariot_ws/packages/wc |
| Status | The prototype's motion software, moved here. It builds with its tests; it is **not ready to carry a person**. See [Open](#open) and [MIGRATION.md](MIGRATION.md) |

## Layout

| Path | What it is |
|---|---|
| `control/` | tracking control: pure pursuit, trajectory projection |
| `trajplan/` | planning libraries: lane map, reference, obstacles, range tracker. Without the optimal-control solver |
| `wc/` | the chair's driving logic without Theia, with its tests |
| `system/wc/`, `src/impl/` | the nodes `WcTraj` (canned paths, stop before an obstacle of the grid), `WcCtrl` (tracking), `WcArbiter` (who drives) |
| `src/lib/`, `proto/` | generated from `system/wc/package.art` by `tools/gen_code.sh`; do not edit |
| `planner/` | empty: the prototype's TrajPlanner node is not moved |

The nodes speak `system.mavlink` of chariot-contracts to the vehicle connector. Build and test go through the chariot master.
`WcTraj` needs the parameter `limits_file` (the master's generated `safety_limits.json`); with the grid stop on (`grid_stop`)
and no valid file it does not drive. With `grid_stop` off, the default, **nothing stops the chair before an obstacle**.

## Open

- **The nodes are built, not run here.** No node test and no closed-loop test with a simulated chair and obstacles.
- **Fault handling.** No common reaction to a lost camera, a stale map or lost odometry; no slower, defensive driving.
  `WcTraj` does not check the age of the grid or of the pose, so a grid that stops arriving is not noticed.
- **The stop before an obstacle** looks along the planned path. It does not sweep the safety box from the chair's measured
  pose, nor count delay and braking distance; the real braking of the chair is not measured.
- **Going on after a stop.** When an obstacle leaves, the chair goes on by itself, however long it stood. Wanted: only
  within the vehicle controller's 5 s before the parking brake (15 s while people are in the way), and after any other stop only on a person's new start.
- One or two occupied grid cells do not stop the chair (three do); neither do cells that no camera sees or whose class is
  unknown. Moving obstacles are not predicted.
- **The rules that decide (chariot-intent) are not connected.** Missing is a message with a permission to drive that expires
  (path or goal, highest speed, reason) towards `WcTraj`, and one back with state and reason of a stop.
- `system.mavlink` has no field for the parking brake, so the arbiter does not know its state.
- No reverse and no turning on the spot; the chair can get stuck in a corner.

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
