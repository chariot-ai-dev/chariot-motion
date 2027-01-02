# planner

The chair's planner (CH-DES-010): from the pose, the ground map, the tracks, the rules' permission and what the guard lets through to a way with speeds, and always a way to come to rest.

| | |
|---|---|
| `planner.hh` | `Planner::step()`: what others call. Every missing, old or unknown input gives only the way to stop |
| `room.hh` | metres to the nearest thing, road, edge or unseen ground, from the map |
| `route.hh` | the line to the goal round what stands there |
| `share.hh`, `course.hh` | the way shared with people: the C++ form of chariot-workbench `cockpit/share.py`, `course.py`, compared with it in `share_test` |
| `motion.hh` | steering as a car steers, speeds by the room that is left, the way to stop |
| `manoeuvre.hh`, `reeds_shepp.hh` | tight corners and parking: a search in portions, one in every step |
| `solver/` | the optimal-control stage: generated C. Without it the candidate is driven |
| `tools/make_scenes.py` | writes `test/data/share_scenes.txt` from the reference |

What holds for every plan:

- A goal is a pose of `base_link`. It has arrived within `goal_near`; parking aims for half of `park_near` and `park_turn`.
- No clock decides anything in here: the work is counted, so the same inputs give the same plan on every machine. Who calls it measures the time and says
  `too_late()`; then only the way to stop is left.
- A way is looked for with `plan_spare` more room than the last check asks, and driven while a third of it is left.
- `searching` is not `no_room`: the first says that it has not finished looking, or looks anew from elsewhere; only the second is an answer.
- Somebody who crosses may give no way. The speeds are compared by how near they would come in the next 3 s, the seconds included in which the chair stands. It drives on only
  if that leaves them 0.20 m, and never faster than the permission and the guard's cap.
- Asked to yield, with no way aside, it goes back 0.4 m as one leg: only after it has stood asked for a second, with at least 0.3 m free, over what it sees now,
  and with nobody waiting behind. From standstill a way ahead never begins backwards.
- Where it finds no way on, it goes back up to 2 m over the ground it came by, and tries from there: three times at one place, only over what it sees now, and
  not at somebody who stands behind it.

Tests: `bazel test //planner/...`, or with g++ alone: all `*.cc` here, `solver/none.cc` and one of `test/*_test.cc`.
