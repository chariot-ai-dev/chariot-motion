#include "wc/planner.hh"

#include <limits>

namespace wc {

namespace { constexpr double kInf = std::numeric_limits<double>::infinity(); }

const char* WcPlanner::to_string(State s) {
    switch (s) { case State::IDLE: return "IDLE"; case State::READY: return "READY"; case State::DRIVING: return "DRIVING";
                 case State::WAITING: return "WAITING"; case State::ENDED: return "ENDED"; }
    return "?";
}

WcPlanner::WcPlanner(PlannerParams p, SafetyLimits box) : p_(std::move(p)), box_(box), gen_(p_.path) {}

void WcPlanner::on_ego(const nc::Pose& pose, double v, double stamp, uint64_t measured) {
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.heading) || !std::isfinite(v)) return;
    if (have_ego_ && measured < ego_ms_) return;
    have_ego_ = true; ego_ = pose; v_ = v; stamp_ = stamp; ego_ms_ = measured;
}

void WcPlanner::on_grid(std::vector<trajplan::GridCell> cells, uint64_t measured) {
    if (have_grid_ && measured < grid_ms_) return;
    have_grid_ = true; cells_ = std::move(cells); grid_ms_ = measured;
}

void WcPlanner::on_mode(Mode m, uint64_t now) {
    have_mode_ = true; mode_ = m; mode_ms_ = now;
    // at once, not at the next tick: AUTO may be back by then
    if ((state_ == State::DRIVING || state_ == State::WAITING) && m != Mode::AUTO)
        end(std::string("the drive was taken: ") + wc::to_string(m), now);
    if (state_ == State::READY && (m == Mode::OVERRIDE || m == Mode::ESTOP))
        end(std::string("not started: ") + wc::to_string(m), now);
}

std::string WcPlanner::lost_input(uint64_t now) const {
    if (!fresh(now, have_ego_, ego_ms_, p_.ego_max_age_ms)) return "pose lost";
    if (p_.grid_stop && !fresh(now, have_grid_, grid_ms_, p_.grid_max_age_ms)) return "obstacle grid lost";
    if (!fresh(now, have_mode_, mode_ms_, p_.mode_max_age_ms)) return "arbiter lost";
    return "";
}

std::string WcPlanner::start(const TrajGenParams& path, uint64_t now) {
    if (!box_.valid()) return "no safety limits";
    if (!p_.stop.valid()) return "no stop model";
    if (state_ == State::DRIVING || state_ == State::WAITING) return "driving: stop first";
    const std::string lost = lost_input(now);
    if (!lost.empty()) return lost;
    if (mode_ == Mode::OVERRIDE || mode_ == Mode::ESTOP) return std::string("arbiter in ") + wc::to_string(mode_);
    if (std::fabs(v_) >= p_.stand_speed) return "the chair is moving";
    if (path.profile != "straight" && path.profile != "circle" && path.profile != "eight" && path.profile != "stop")
        return "unknown profile";
    for (double d : {path.v_cruise, path.accel, path.decel, path.s_stop, path.horizon})
        if (!std::isfinite(d) || d <= 0) return "bad path parameter";
    if (!std::isfinite(path.radius) || std::fabs(path.radius) < 0.5) return "bad radius";
    gen_ = TrajGen(path); gen_.anchor(ego_);
    started_at_ = ego_;
    state_ = State::READY; reason_ = "waiting for AUTO"; since_ms_ = now;
    held_ = kInf; proving_ = false; standing_ = false; braking_ = false; s_go_ = 0; stop_ = {};
    return "";
}

void WcPlanner::end(const std::string& why, uint64_t now) {
    if (state_ == State::ENDED) return;                        // the first reason is the reason
    braking_ = state_ == State::DRIVING || state_ == State::WAITING;
    state_ = State::ENDED; reason_ = why; since_ms_ = now;
}

nc::Trajectory WcPlanner::standing_trajectory() {
    auto tr = gen_.plan(stamp_, ++seq_);                       // the path stays, for the steering while it brakes
    for (auto& pt : tr.points) { pt.velocity = 0; pt.acceleration = 0; }
    return tr;
}

// The path's own profile speeds up only at its beginning. After a stop on the way the same rise begins again.
void WcPlanner::speed_up_gently(nc::Trajectory& tr) const {
    double s = gen_.s_ego() - s_go_;
    for (size_t i = 0; i < tr.points.size(); ++i) {
        if (i) s += std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
        tr.points[i].velocity = std::min(tr.points[i].velocity,
                                         std::sqrt(p_.stand_speed * p_.stand_speed + 2 * gen_.params().accel * std::max(0.0, s)));
    }
}

// A nearer stop point holds at once. A further one, or none, holds after it was seen without a break for clear_ms: an
// obstacle that comes and goes in the grid keeps the chair where the nearest sighting put it.
void WcPlanner::hold_obstacle(uint64_t now) {
    const double seen = stop_.stop ? gen_.s_ego() + stop_.s_stop : kInf;
    if (seen <= held_ + 0.1) { held_ = std::min(held_, seen); proving_ = false; return; }
    if (!proving_) { proving_ = true; prove_since_ = now; further_ = seen; }
    further_ = std::min(further_, seen);
    if (now - prove_since_ >= p_.clear_ms) { held_ = further_; proving_ = false; }
}

bool WcPlanner::tick(uint64_t now, nc::Trajectory* out) {
    if (state_ == State::IDLE) return false;
    if (state_ != State::ENDED) {
        const std::string lost = lost_input(now);
        if (!lost.empty()) end(lost, now);
    }
    if (state_ == State::READY) {
        if (std::hypot(ego_.x - started_at_.x, ego_.y - started_at_.y) > p_.max_shift) end("moved before the drive began", now);
        else if (now - since_ms_ > p_.start_valid_ms) end("the start expired", now);
        else if (mode_ != Mode::AUTO) { *out = standing_trajectory(); return true; }
        else { state_ = State::DRIVING; reason_ = "driving"; standing_ = false; }
    }
    if (state_ == State::DRIVING || state_ == State::WAITING) {
        const bool stands = std::fabs(v_) < p_.stand_speed;
        if (stands && !standing_) stand_since_ = now;
        standing_ = stands;
        gen_.advance(ego_.x, ego_.y);
        if (stands) s_go_ = gen_.s_ego();
        auto tr = gen_.plan(stamp_, seq_ + 1);
        if (std::fabs(nc::project(tr, ego_).lateral) > p_.max_offset) end("off the path", now);
        else if (stands && gen_.done()) end("arrived", now);
        else if (stands && now - stand_since_ >= kControllerWaitMs)
            end(state_ == State::WAITING ? "the way stayed blocked" : "the chair did not move", now);
        else {
            stop_ = p_.grid_stop ? wc::grid_stop(tr, ego_, v_, cells_, box_, p_.grid, p_.stop) : GridStop{};
            hold_obstacle(now);
            speed_up_gently(tr);
            if (std::isfinite(held_)) cap_to_stop(tr, held_ - gen_.s_ego(), v_, p_.grid, p_.stop);
            const bool waits = stands && std::isfinite(held_) && tr.points.front().velocity < p_.stand_speed;
            state_ = waits ? State::WAITING : State::DRIVING;
            reason_ = waits ? "the way is blocked" : "driving";
            ++seq_;
            *out = std::move(tr);
            return true;
        }
    }
    // ENDED: zero until it stands (3 s at most: without a pose nobody can tell), then silence
    if (braking_ && ((std::fabs(v_) < p_.stand_speed && fresh(now, have_ego_, ego_ms_, p_.ego_max_age_ms)) || now - since_ms_ > 3000))
        braking_ = false;
    if (!braking_) return false;
    *out = standing_trajectory();
    return true;
}

}  // namespace wc
