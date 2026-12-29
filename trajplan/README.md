# trajplan

Pure planning libraries, no solver: `lanemap`, `obstacles` (with the reference along a path), `range_tracker`.
chariot-workbench may link them. The defaults in `ObstacleParams` are a car's, never the chair's. `path_obstacles` is for a
car only ([MIGRATION.md](../MIGRATION.md), Traps); the chair uses `grid_limit`.
