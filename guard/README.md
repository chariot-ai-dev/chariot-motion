# guard

Follower, faults and last check: `ChairGuard` (`chair_guard.hh`) is the last program before the wheels.

## What the last check does not prevent

The last check has one answer, a stop, and it does not count a person who would walk into the chair just as well if it stood where it is:
somebody who comes from the side or from behind can still walk into it, and the stop itself may leave the chair in their way.
Example (drawn hall `mixed`, 0.2 people per m², seed 20026): a person crossed close behind the moving chair at 1 m/s and met its rear corner
while it braked; a stop begun 0.4 s before the first refusal still left 0.2 m, so this is the planner's to see early, not the check's.
