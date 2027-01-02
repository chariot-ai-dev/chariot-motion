// wc_grid.hh: the wheelchair's stop on perception: the SPR grid's occupied cells -> the planner's own
// trajplan::grid_limit (reused, not duplicated) -> a speed cap along WcTraj's path.
//   GridMemory  occupied cells in the MAP frame (each SPR frame placed at its capture pose), k-of-n persistence
//               on 0.10 m bins: one phantom frame does not stop the chair, a standing obstacle stays
//   EgoHistory  the chair's pose by CLOCK_REALTIME (EgoState.wall_ns) for the frames' capture times
//   grid_stop() the trajectory -> trajplan::Reference -> grid_limit (the safety box) -> the cap
#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

#include "nina_control/nina_control.hh"
#include "trajplan/trajplan.hh"
#include "wc/safety_limits.hh"

namespace wc {

// The size of the chair is not here: it comes from SafetyLimits.
struct GridParams {
    double min_gap = 0.6;          // m, the safety box's front -> the obstacle at the stop
    double decel = chair::num::decel_comfort;  // m/s^2, the cap's deceleration (a seated person)
    double range = 8.0;            // m
    int min_cells = 3;             // cells in the swept box that make a stop
    int persist_k = 2, persist_n = 3;   // a bin counts if occupied in k of the last n frames
};

struct EgoSample { uint64_t wall_ns; double x, y, heading; };

class EgoHistory {
public:
    void add(const EgoSample& s) { h_.push_back(s); while (h_.size() > 200) h_.pop_front(); }
    // the pose at t (linear between samples; false if t is outside the last ~4 s or there is no sample)
    bool at(uint64_t t, EgoSample* out) const;
private:
    std::deque<EgoSample> h_;
};

class GridMemory {
public:
    explicit GridMemory(GridParams p = {}) : p_(p) {}
    // one SPR frame's occupied cells in base_link (x forward, y left, m), placed at the capture pose
    void add_frame(const std::vector<std::pair<float, float>>& base_cells, const EgoSample& pose_at_capture);
    std::vector<trajplan::GridCell> cells() const;     // the bins occupied in >= k of the last n frames
    size_t frames() const { return frames_.size(); }
private:
    GridParams p_;
    std::deque<std::vector<int64_t>> frames_;           // per frame: the occupied map bins (keys)
};

struct GridStop {
    bool stop = false;
    double s_obstacle = 0;     // m along the path from base_link: the obstacle's near face
    double s_stop = 0;         // base_link's stop position along the path (>= 0): the box min_gap before the obstacle
    int cells = 0;             // persistent cells considered
};

// Caps tr's velocities so that the front of the safety box stops min_gap before the first obstacle that the box, swept
// along the path, would touch. An obstacle already inside the box means: stand.
GridStop grid_stop(nina_control::Trajectory& tr, const std::vector<trajplan::GridCell>& cells, const SafetyLimits& box,
                   const GridParams& p);

}  // namespace wc
