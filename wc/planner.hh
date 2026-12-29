// planner.hh: when the chair drives itself, and how fast. The node WcTraj is a thin shell around this class; the closed
// loop in chariot-workbench drives the same code. No Theia, no I/O, time injected.
//
//   IDLE     nobody asked. Nothing is published.
//   READY    a person asked (start). A standing trajectory is published until the arbiter is in AUTO.
//   DRIVING  AUTO: the canned path, capped before the first obstacle the safety box would touch.
//   WAITING  as DRIVING, but the chair stands before an obstacle. It goes on by itself when the way has been clear for
//            clear_ms, but only within kControllerWaitMs of standing.
//   ENDED    the drive is over, with a reason. Zero speed is published until the chair stands, then nothing, whatever
//            happens to the inputs. Only a new start(), given after the end, leads out.
//
// What ends a drive: a person's stop, the end of the path, the arbiter leaving AUTO (takeover, e-stop, controller out of
// GUIDED, parking brake, disengage), a lost or stale input, the chair off its path, and kControllerWaitMs of standing.
#pragma once
#include <memory>
#include <string>

#include "wc/safety_limits.hh"
#include "wc/wc_core.hh"
#include "wc/wc_grid.hh"

namespace wc {

// THE place in this repository for the time after which the vehicle controller ends self-driving. It sets the parking
// brake when a chair in GUIDED has not moved for this long (AP_HAL_ZEPHYR_MB_GUIDED_WAIT_S in the firmware's Kconfig).
// The controller's own state always wins over this copy: see on_mode().
constexpr uint64_t kControllerWaitMs = 5000;

// Two clocks of one host never agree to the millisecond; a stamp further ahead than this is wrong.
constexpr uint64_t kAheadMs = 50;

// The monotonic time (ms) of a measurement stamped with the wall clock (ns). false: the stamp is ahead of the clock.
inline bool measured_ms(uint64_t wall_stamp_ns, uint64_t now_wall_ns, uint64_t now_ms, uint64_t* out) {
    if (wall_stamp_ns > now_wall_ns) { *out = now_ms; return wall_stamp_ns - now_wall_ns <= kAheadMs * 1000000ull; }
    const uint64_t age = (now_wall_ns - wall_stamp_ns) / 1000000ull;
    *out = age < now_ms ? now_ms - age : 0;
    return true;
}

struct PlannerParams {
    TrajGenParams path;                  // what a start does not say
    GridParams grid;
    StopModel stop;
    bool     grid_stop = true;           // false: drive blind. For benches without obstacles only
    uint64_t ego_max_age_ms = 300;       // the pose
    uint64_t grid_max_age_ms = 600;      // the obstacles, from their capture (10 Hz: five frames missing)
    uint64_t mode_max_age_ms = 1500;     // the arbiter's 2 Hz mode
    uint64_t clear_ms = 1000;            // the way must have been clear this long before the chair goes on
    uint64_t start_valid_ms = 45000;     // a start that never became a drive (arming may take 38 s)
    double   stand_speed = 0.05;         // m/s: below this the chair stands
    double   max_offset = 0.4;           // m beside the path: not the motion that was checked
    double   max_shift = 0.3;            // m moved between start and drive: not the place where a person said go
};

class WcPlanner {
public:
    enum class State : uint8_t { IDLE, READY, DRIVING, WAITING, ENDED };
    static const char* to_string(State s);

    // Without valid limits every start is refused.
    WcPlanner(PlannerParams p, SafetyLimits box);

    // A person's word. "" = accepted, otherwise why not.
    std::string start(const TrajGenParams& path, uint64_t now);
    void stop(uint64_t now) { if (state_ != State::IDLE) end("asked to stop", now); }

    // The inputs, with the monotonic time of the MEASUREMENT (not of the arrival), ms. `stamp` is the pose's own clock,
    // s: the controller compares trajectories with it. An input older than what is known already is ignored.
    void on_ego(const nc::Pose& pose, double v, double stamp, uint64_t measured);
    // the grid's occupied cells (map frame) of one frame
    void on_grid(std::vector<trajplan::GridCell> cells, uint64_t measured);
    void on_mode(Mode m, uint64_t now);

    // Every 50 ms. true: publish *out. Every trajectory it gives after the end of a drive has zero speed.
    bool tick(uint64_t now, nc::Trajectory* out);

    State state() const { return state_; }
    const std::string& reason() const { return reason_; }
    const GridStop& last_stop() const { return stop_; }
    const TrajGen& path() const { return gen_; }
    size_t cells() const { return cells_.size(); }
    const PlannerParams& params() const { return p_; }
    uint64_t standing_ms(uint64_t now) const { return standing_ && now > stand_since_ ? now - stand_since_ : 0; }

private:
    static bool fresh(uint64_t now, bool have, uint64_t at, uint64_t limit) {
        return have && at <= now + kAheadMs && now <= at + limit;      // a time ahead of now is no measurement time
    }
    std::string lost_input(uint64_t now) const;     // "" = every input is there and young enough
    void end(const std::string& why, uint64_t now);
    void hold_obstacle(uint64_t now);               // the filter against flicker
    void speed_up_gently(nc::Trajectory& tr) const;
    nc::Trajectory standing_trajectory();

    PlannerParams p_;
    SafetyLimits box_;
    TrajGen gen_;
    State state_ = State::IDLE;
    std::string reason_ = "no start yet";
    unsigned seq_ = 0;

    bool have_ego_ = false; nc::Pose ego_; double v_ = 0, stamp_ = 0; uint64_t ego_ms_ = 0;
    bool have_grid_ = false; std::vector<trajplan::GridCell> cells_; uint64_t grid_ms_ = 0;
    bool have_mode_ = false; Mode mode_ = Mode::MANUAL; uint64_t mode_ms_ = 0;

    uint64_t since_ms_ = 0;                          // READY / ENDED: since when
    nc::Pose started_at_;
    bool standing_ = false; uint64_t stand_since_ = 0;
    double s_go_ = 0;                                // where on the path it last stood: it speeds up from there
    GridStop stop_;
    // the obstacle's stop point that holds, along the path (inf: none), and a further one that has to prove itself
    double held_ = 0, further_ = 0; bool proving_ = false; uint64_t prove_since_ = 0;
    bool braking_ = false;
};

}  // namespace wc
