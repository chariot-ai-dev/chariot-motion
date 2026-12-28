# chariot-motion

Trajectory, tracking control and the chair application nodes.

| | |
|---|---|
| Boundary | L2 motion |
| Governing docs | [CH-DES-001-vehicle-and-motion-control](https://github.com/chariot-ai-dev/chariot-docs/blob/main/design/CH-DES-001-vehicle-and-motion-control.md) |
| Layout decision | [ADR-005](https://github.com/chariot-ai-dev/chariot-docs/blob/main/adr/ADR-005-repository-layout-and-locks.md), [CH-ARC-002](https://github.com/chariot-ai-dev/chariot-docs/blob/main/architecture/CH-ARC-002-platform-and-repositories.md) |
| Prototype provenance | planner@08b041f (trajplan, TrajPlanner), carla_ws/nina_control, chariot_ws/packages/wc |
| Status | Skeleton. No code migrated yet; each move is its own PR with a [migration record](https://github.com/chariot-ai-dev/chariot-docs/blob/main/migration/README.md). |

## Layout

| Path | Purpose |
|---|---|
| `trajplan/` | shared planning libraries: obstacles, reference, lanemap, grid_limit, OCP (allowlisted for the workbench) |
| `control/` | pure pursuit and longitudinal control (ex nina_control; allowlisted for the workbench) |
| `wc/` | WcTraj, WcCtrl, WcArbiter |
| `planner/` | the TrajPlanner node (car and wc profiles); wayplan retired after reconciliation |
| `test/` | unit and contract tests |

## Rules

- Depends only on `chariot-contracts`, the pinned platform (Theia/Artheia), and libraries approved in `chariot/manifests/dependencies.yaml`. No production dependency on chariot-workbench, chariot-testing or chariot-learning.
- System compositions live in the `chariot` master, not here.
- No binaries, model weights, datasets or key material in Git: artefacts are referenced by id and hash.
