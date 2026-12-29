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
