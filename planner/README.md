# planner

The chair's planner (CH-DES-010): from the pose, the ground map, the tracks and the rules' permission to a way with speeds, and always a way to come to rest.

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

Tests: `bazel test //planner/...`, or with g++ alone: all `*.cc` here, `solver/none.cc` and one of `test/*_test.cc`.
