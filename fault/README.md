# fault

One table, [drive_level.json](drive_level.json), turns the health of the inputs into one level for driving. The values are
**first values for the drive test**: chosen, not measured.

| Input | Fault | Level |
|---|---|---|
| a camera | says so, or its last frame is older than its limit | DEFENSIVE; more than `max_lost` at once: STOP |
| cameras together | none that works looks straight ahead | STOP |
| the map | refused frames in a row since the last one it took | DEFENSIVE |
| the map | last frame it took is older than its limit | STOP |
| odometry | older than its limit | STOP |
| arbiter | silent | STOP |
| link to the vehicle controller | not up, or no word of it | STOP |
| trajectory | older than `slow_after_ms`: slow down; older than `max_age_ms` | the drive ends (watched by `WcControl` and the arbiter) |
| command | older than its limit | not forwarded (the arbiter's gate) |

**DEFENSIVE:** at most `speed_mps`, `gap_m` before an obstacle, and the front of the chair does not go where only a lost
camera would look. It ends by itself after `normal_again_after_ms` without a fault. **STOP** ends the drive; only a person's
new start begins another.

**Theia's health management (PHM)** is not used here. It watches processes (dead, restarted, late) and not the age of a
camera's frames; the ages above also catch a process that died. Its level per process could become one more input.

**Missing:** no message in chariot-contracts says how a camera is, or how many frames the map refused.
