// wc_grid.hh: the wheelchair's stop on perception: the SPR grid's occupied cells -> the planner's own
// trajplan::grid_limit (reused, not duplicated) -> a speed cap along WcTraj's path.
//   GridMemory  occupied cells in the MAP frame (each SPR frame placed at its capture pose), k-of-n persistence
//               on 0.10 m bins: one phantom frame does not stop the chair, a standing obstacle stays
//   EgoHistory  the chair's pose by CLOCK_REALTIME (EgoState.wall_ns) for the frames' capture times
//   StopModel   how far the chair runs on after it is told to stop: STATED ASSUMPTIONS, nothing is measured
//   grid_stop() the motion the chair will make from where it IS -> trajplan::Reference -> grid_limit (the safety box)
//   cap_to_stop() the trajectory's speeds so that it stands there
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
    double min_gap = 0.6;          // m, the safety box's front -> the obstacle at the stop (the map's and the pose's error)
    double range = 8.0;            // m
    int min_cells = 1;             // one 0.10 m bin is a stop: a table leg is no more. Noise is persist_k's matter
    int persist_k = 2, persist_n = 3;   // a bin counts if occupied in k of the last n frames
};

struct StopModel {
    // From the moment an obstacle's cells arrive until the speed falls: planning 0.05 s, control 0.04 s, the connector's
    // setpoint 0.05 s, the autopilot and the motors' lag 0.36 s. ASSUMED: to be measured on the chair.
    double delay_s = 0.5;
    double decel = 0.7;            // m/s^2, comfortable for a seated person. ASSUMED: to be measured on the chair
    bool valid() const { return std::isfinite(delay_s) && delay_s >= 0 && std::isfinite(decel) && decel > 0; }
    double distance(double v) const { v = std::fabs(v); return v * delay_s + v * v / (2 * decel); }
    // The highest speed at `room` metres before the stop point such that the chair stands
    //   - at the stop point, if it brakes as assumed;
    //   - still before the obstacle (gap further on), if it brakes with HALF of that.
    double speed_for(double room, double gap) const;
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

// The first place where the safety box, swept along the motion, touches an obstacle. The motion is the one the controller
// will make: ChairPursuit's law from the chair's REAL pose along `tr` to its end, and straight on for as far as the speed
// `v` carries it. s_stop may be 0: stand. An obstacle inside the box now means 0.
GridStop grid_stop(const nina_control::Trajectory& tr, const nina_control::Pose& pose, double v,
                   const std::vector<trajplan::GridCell>& cells, const SafetyLimits& box, const GridParams& p,
                   const StopModel& m);

// Lowers tr's speeds so that the chair, now at speed v at tr's first point, stands `room` metres further on. A chair
// already too fast for that gets zero at once: the hardest braking there is.
void cap_to_stop(nina_control::Trajectory& tr, double room, double v, const GridParams& p, const StopModel& m);

}  // namespace wc
