// wc_grid.hh: the wheelchair's stop on perception: the SPR grid's occupied cells -> the planner's own
// trajplan::grid_limit (reused, not duplicated) -> a speed cap along WcTraj's path.
//   GridMemory  occupied cells in the MAP frame (each SPR frame placed at its capture pose), k-of-n persistence
//               on 0.10 m bins: one phantom frame does not stop the chair, a standing obstacle stays
//   EgoHistory  the chair's pose by CLOCK_REALTIME (EgoState.wall_ns) for the frames' capture times
//   grid_stop() the trajectory -> trajplan::Reference -> grid_limit (the chair's footprint) -> the cap
#pragma once
#include <cmath>
#include <cstdint>
#include <deque>
#include <map>
#include <vector>

#include "nina_control/nina_control.hh"
#include "trajplan/trajplan.hh"

namespace wc {

struct GridParams {
    double ego_front = 0.80;       // m, the rear drive-axle midpoint (base_link) -> the front (chair geometry v3)
    double ego_half_width = 0.32;  // m
    double lat_margin = 0.12;      // m
    double min_gap = 0.6;          // m, front -> obstacle at the stop
    double decel = 0.7;            // m/s^2, the cap's deceleration (a seated person)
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
    double s_obstacle = 0;     // m along the path from base_link: the obstacle's near edge (the front touches it)
    double s_stop = 0;         // base_link's stop position along the path: front min_gap before the obstacle (>= 0)
    int cells = 0;             // persistent cells considered
    bool near_guard = false;   // stopped by the near-zone guard (an obstacle right in front), not by grid_limit
};

// Caps tr's velocities so the chair stops min_gap before the first grid obstacle on its path.
GridStop grid_stop(nina_control::Trajectory& tr, const std::vector<trajplan::GridCell>& cells, const GridParams& p);

}  // namespace wc
