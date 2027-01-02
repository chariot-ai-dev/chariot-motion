// wc_core.hh: the wheelchair composition's logic without Theia (unit-tested in wc_core_test.cc):
//   TrajGen    canned trajectories anchored at the chair's pose
//   WcControl  trajectory tracking for a skid-steer base behind ArduRover's speed loop
//              (the lateral law is nina_control's pure pursuit)
//   Arbiter    who drives: the gate in the command path and the engage / e-stop sequences towards
//              the MAVLink connector
// Frames: ENU, x east, y north, heading CCW from +x, the drive-axle centre (the contracts' frame).
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <string>

#include "chair/numbers.hh"
#include "wc/mav_names.hh"
#include "nina_control/nina_control.hh"

namespace wc {

namespace nc = nina_control;

// ---------------------------------------------------------------------------------------------------
// TrajGen: a path by arc length from an anchor pose, a speed profile along it, sampled in time.
struct TrajGenParams {
    std::string profile = "off";   // off | straight | circle | eight | stop
    double v_cruise = chair::num::speed_start;  // m/s
    double radius = 3.0;           // m, circle / eight (+ = left first)
    double accel = 0.4;            // m/s^2, speeding up
    double decel = 0.5;            // m/s^2, the stop: a figure's own, gentler than decel_comfort
    double s_stop = 10.0;          // m along the path: where the stop profile (and every profile) ends
    double horizon = 6.0;          // s
    double dt = 0.1;               // s (the contract's 0.1)
};

class TrajGen {
public:
    explicit TrajGen(TrajGenParams p) : p_(p) {}
    void anchor(const nc::Pose& at) { a_ = at; s_ego_ = 0; anchored_ = true; }
    bool anchored() const { return anchored_; }
    bool active() const { return p_.profile != "off"; }

    struct PathPt { double x, y, h, k; };
    PathPt path_at(double s) const {
        if (p_.profile == "circle") return arc(a_.x, a_.y, a_.heading, p_.radius, s);
        if (p_.profile == "eight") {
            // a full circle to the left, then a full circle to the right, through the anchor
            const double C = 2 * M_PI * std::fabs(p_.radius);
            const double m = std::fmod(std::max(0.0, s), 2 * C);
            return m < C ? arc(a_.x, a_.y, a_.heading, p_.radius, m)
                         : arc(a_.x, a_.y, a_.heading, -p_.radius, m - C);
        }
        return {a_.x + s * std::cos(a_.heading), a_.y + s * std::sin(a_.heading), a_.heading, 0.0};
    }
    // Speed along the path: from rest at `accel`, cruise, and down to rest at s_stop at `decel`.
    double vel_at(double s) const {
        double v = std::min(p_.v_cruise, std::sqrt(0.05 * 0.05 + 2.0 * p_.accel * std::max(0.0, s)));
        v = std::min(v, std::sqrt(std::max(0.0, 2.0 * p_.decel * (p_.s_stop - s))));
        return v;
    }
    // The chair's arc length on the path: the closest point ahead of the last one (never backwards,
    // at most `window` forward: a figure crosses itself).
    double advance(double x, double y, double window = 1.5) {
        double best = s_ego_, bd = 1e18;
        for (double s = s_ego_; s <= s_ego_ + window; s += 0.02) {
            const PathPt q = path_at(s);
            const double d = (q.x - x) * (q.x - x) + (q.y - y) * (q.y - y);
            if (d < bd) { bd = d; best = s; }
        }
        s_ego_ = std::min(best, p_.s_stop);
        return s_ego_;
    }
    double s_ego() const { return s_ego_; }
    bool done() const { return anchored_ && s_ego_ >= p_.s_stop - 0.05; }

    // The trajectory from the chair's place on the path, stamped `stamp` (the EgoState's time, s).
    nc::Trajectory plan(double stamp, unsigned sequence) const {
        nc::Trajectory tr; tr.stamp = stamp; tr.sequence = sequence;
        double s = s_ego_;
        const int n = std::min(80, int(p_.horizon / p_.dt) + 1);
        for (int i = 0; i < n; ++i) {
            const PathPt q = path_at(s);
            const double v = vel_at(s);
            const double v2 = vel_at(s + std::max(v, 0.05) * p_.dt);
            tr.points.push_back({q.x, q.y, q.h, q.k, v, (v2 - v) / p_.dt, i * p_.dt});
            s = std::min(p_.s_stop, s + std::max(v, s < p_.s_stop - 1e-3 ? 0.05 : 0.0) * p_.dt);
        }
        return tr;
    }
    const TrajGenParams& params() const { return p_; }

private:
    static PathPt arc(double x0, double y0, double h0, double R, double s) {
        const double h = h0 + s / R;
        return {x0 + R * (std::sin(h) - std::sin(h0)), y0 - R * (std::cos(h) - std::cos(h0)), h, 1.0 / R};
    }
    TrajGenParams p_;
    nc::Pose a_;
    double s_ego_ = 0;
    bool anchored_ = false;
};

// ---------------------------------------------------------------------------------------------------
// ChairPursuit: pure pursuit on nina_control's projection and arc functions (reused), with the chair's
// scale. nina_control::PurePursuit itself holds its last output whenever the goal is nearer than 1 m
// (a constant for the car's >= 3 m lookahead): with the chair's 0.6 m lookahead it would never steer.
struct ChairPursuitParams {
    double wheelbase = 0.6;        // m, virtual: the Ackermann form's (cancels out in omega)
    double lookahead_min = 0.6;    // m
    double lookahead_time = 0.8;   // s
    double min_goal = 0.2;         // m: a nearer goal gives no direction (the path ends under the chair)
    double max_steer = 1.2;        // rad
    double steer_rate = 3.0;       // rad/s
};
class ChairPursuit {
public:
    explicit ChairPursuit(ChairPursuitParams p) : p_(p) {}
    double steer(const nc::Trajectory& tr, const nc::Pose& p, double v, double dt) {
        ld_ = std::max(p_.lookahead_min, p_.lookahead_time * std::fabs(v));
        const nc::Projection pr = nc::project(tr, p);
        goal_ = nc::at_arc(tr, pr.s + ld_);
        const double dx = goal_.x - p.x, dy = goal_.y - p.y;
        const double ld = std::hypot(dx, dy);
        if (ld < p_.min_goal) return last_;
        const double alpha = nc::wrap_pi(std::atan2(dy, dx) - p.heading);
        double d = std::atan2(2.0 * p_.wheelbase * std::sin(alpha), ld);
        d = std::clamp(d, -p_.max_steer, p_.max_steer);
        const double dmax = p_.steer_rate * dt;
        d = std::clamp(d, last_ - dmax, last_ + dmax);
        last_ = d;
        return d;
    }
    double lookahead() const { return ld_; }
    void reset() { last_ = 0; }
private:
    ChairPursuitParams p_;
    double last_ = 0, ld_ = 0;
    nc::TrajPoint goal_;
};

// WcControl: Trajectory + pose -> (speed, steer) for the connector's Ackermann form
// (omega = v tan(steer) / wheelbase; with pure pursuit the virtual wheelbase cancels out).
// ArduRover closes the speed loop, so the longitudinal command is the reference speed itself, with the
// contract's stale rules: no new trajectory for 300 ms = slow down at the comfort rate along the last
// path, 1 s = stop.
struct WcControlParams {
    double wheelbase = 0.6;        // m, virtual
    double lookahead_min = 0.6;    // m
    double lookahead_time = 0.8;   // s
    double max_steer = 1.2;        // rad
    double steer_rate = 3.0;       // rad/s
    double v_max = chair::num::speed_max;  // m/s
    double comfort_decel = chair::num::decel_comfort;  // m/s^2
    double stale_soft = chair::num::command_age_max;   // s
    double stale_hard = 1.0;       // s
    double stop_speed = 0.05;      // m/s: below this reference the chair is asked to stand
};

struct WcControlOut {
    bool   valid = false;          // false: no usable trajectory, nothing to command
    double speed = 0, steer = 0;   // m/s, rad (+ left)
    double v_ref = 0, lat_err = 0, head_err = 0, lookahead = 0, s_path = 0;
    int    stale = 0;              // 0 fresh, 1 slowing, 2 stopped
    unsigned sequence = 0;
};

class WcControl {
public:
    explicit WcControl(WcControlParams p) : p_(p), pp_(pp_params(p)) {}
    // false: rejected by the contract (fewer than 5 points or non-increasing time); the previous one stays
    bool set_trajectory(const nc::Trajectory& tr) {
        if (!tr.valid()) { ++rejected_; return false; }
        cur_ = tr; have_ = true;
        return true;
    }
    WcControlOut step(const nc::Pose& pose, double v, double now) {
        WcControlOut o;
        if (!have_) return o;
        const double dt = last_t_ > 0 && now > last_t_ ? std::min(now - last_t_, 0.5) : 0.04;
        last_t_ = now;
        const double age = now - cur_.stamp;
        const nc::TrajPoint ref = cur_.at_time(now);
        double v_ref = std::clamp(ref.velocity, -p_.v_max, p_.v_max);
        if (age > p_.stale_hard || age < -0.5) { o.stale = 2; v_ref = 0; }       // (a stamp from the future: refuse)
        else if (age > p_.stale_soft) { o.stale = 1; v_ref = std::max(0.0, std::min(v_ref, last_v_ - p_.comfort_decel * dt)); }
        if (std::fabs(v_ref) < p_.stop_speed) v_ref = 0;
        const bool standing = v_ref == 0 && std::fabs(v) < 0.1;
        const double steer = standing ? 0.0 : pp_.steer(cur_, pose, std::max(std::fabs(v), std::fabs(v_ref)), dt);
        if (standing) pp_.reset();
        const nc::Projection pr = nc::project(cur_, pose);
        last_v_ = v_ref;
        o.valid = true; o.speed = v_ref; o.steer = steer; o.v_ref = ref.velocity;
        o.lat_err = pr.lateral; o.head_err = pr.heading_err; o.lookahead = pp_.lookahead();
        o.s_path = pr.s; o.sequence = cur_.sequence;
        return o;
    }
    unsigned rejected() const { return rejected_; }
    bool have() const { return have_; }

private:
    static ChairPursuitParams pp_params(const WcControlParams& p) {
        ChairPursuitParams q;
        q.wheelbase = p.wheelbase; q.lookahead_min = p.lookahead_min; q.lookahead_time = p.lookahead_time;
        q.max_steer = p.max_steer; q.steer_rate = p.steer_rate;
        return q;
    }
    WcControlParams p_;
    ChairPursuit pp_;
    nc::Trajectory cur_;
    bool have_ = false;
    double last_t_ = 0, last_v_ = 0;
    unsigned rejected_ = 0;
};

// ---------------------------------------------------------------------------------------------------
// Arbiter: who drives. The gate forwards the controller's command to the connector only in AUTO.
// It turns operator requests into the connector's requests (MavCtlIf) in order, and the connector's
// events into mode changes (LINK_STALE -> e-stop, YIELD_* -> override, the parking brake -> manual).
// The parking brake: the controller closes it when the chair has stood for a while (stand_to_brake, stand_to_brake_people), and only a person releases it. That
// ends AUTO like any explained stop. It is no e-stop, nothing here tries to open it, and nobody is engaged by its release.
enum class Mode : uint8_t { MANUAL, ENGAGING, AUTO, OVERRIDE, ESTOP };
inline const char* to_string(Mode m) {
    switch (m) { case Mode::MANUAL: return "MANUAL"; case Mode::ENGAGING: return "ENGAGING";
                 case Mode::AUTO: return "AUTO"; case Mode::OVERRIDE: return "OVERRIDE"; default: return "ESTOP"; }
}
enum class Req : uint8_t { STATUS, ENGAGE, DISENGAGE, ESTOP, RELEASE, DISARM };
// what the node must ask the connector (MavRequestKind numbers)
enum class MavAct : uint8_t { SET_HOLD = 1, ARM = 2, DISARM = 3, ENGAGE = 4, DISENGAGE = 5, ESTOP = 6, RELEASE = 7 };

struct ArbiterParams {
    uint64_t health_timeout_ms = 1500;   // the connector's MavHealth (2 Hz) silent: it is gone
    uint64_t step_timeout_ms = 4000;     // one step of the engage sequence
    uint64_t arm_timeout_ms = 30000;     // ArduPilot's pre-arm checks may need time
    uint64_t arm_retry_ms = 2000;
    uint64_t drive_lost_ms = 400;        // AUTO but the connector is not driving
    uint64_t stand_ms = uint64_t(1000 * chair::num::stand_to_brake) - 500;  // stood so long: a stop then is the brake's. The earliest it can close, also
                                                                            // while it waits for people: when that word is lost it closes at once
    uint64_t brake_near_ms = 3000;       // its text and the change of mode come within this, in any order
};

class Arbiter {
public:
    explicit Arbiter(ArbiterParams p = {}) : p_(p) {}

    Mode mode() const { return mode_; }
    const std::string& reason() const { return reason_; }
    bool forward() const { return mode_ == Mode::AUTO; }

    // "" = accepted, otherwise why not
    std::string request(Req r, uint64_t now) {
        switch (r) {
            case Req::STATUS: return "";
            case Req::ESTOP: enter_estop("requested", now); return "";
            case Req::RELEASE:
                if (mode_ != Mode::ESTOP) return "not in ESTOP";
                acts_.clear(); acts_.push_back(MavAct::RELEASE); set(Mode::MANUAL, "released"); return "";
            case Req::DISENGAGE:
                if (mode_ == Mode::ESTOP) return "ESTOP: release first";
                acts_.clear();
                // the operator owns the chair in OVERRIDE: only our claim is dropped, no mode is forced
                acts_.push_back(mode_ == Mode::OVERRIDE ? MavAct::RELEASE : MavAct::DISENGAGE);
                if (mode_ != Mode::OVERRIDE && yield_is_over()) acts_.push_back(MavAct::RELEASE);
                set(Mode::MANUAL, "disengaged"); return "";
            case Req::DISARM:
                if (mode_ == Mode::ESTOP) return "ESTOP: release first";
                acts_.clear();
                if (mode_ != Mode::OVERRIDE) acts_.push_back(MavAct::DISENGAGE);
                if (yield_is_over()) acts_.push_back(MavAct::RELEASE);
                acts_.push_back(MavAct::DISARM);
                set(Mode::MANUAL, "disarmed"); return "";
            case Req::ENGAGE:
                if (mode_ == Mode::ESTOP) return "ESTOP: release first";
                if (mode_ == Mode::AUTO || mode_ == Mode::ENGAGING) return "";
                if (!fresh(now)) return "no connector";
                if (link_ != mav::Link::UP) return "link not UP";
                if (!ekf_ok_) return "no EKF position";
                // the operator's mode is the operator's: they hand back by selecting HOLD
                if (mode_ == Mode::OVERRIDE && rover_mode_ != mav::HOLD) return "operator has the chair: hand back in HOLD";
                if (armed_ && rover_mode_ != mav::HOLD) return "armed outside HOLD: the operator's";
                acts_.clear();
                // the connector keeps a yield until it is released; after the brake it may be one without our OVERRIDE
                if (mode_ == Mode::OVERRIDE || drive_ == mav::Drive::YIELDED) acts_.push_back(MavAct::RELEASE);
                set(Mode::ENGAGING, "engage requested");
                phase_ = Phase::START; phase_ms_ = now; engage_ms_ = now; last_arm_ms_ = 0;
                return "";
        }
        return "unknown request";
    }

    // --- the connector's feeds
    void on_health(mav::Link link, mav::Drive drive, uint64_t now) {
        link_ = link; drive_ = drive; health_ms_ = now; have_health_ = true;
    }
    void on_state(uint32_t rover_mode, bool armed, bool ekf_ok, uint64_t now, mav::Brake brake = mav::Brake::UNKNOWN) {
        rover_mode_ = rover_mode; armed_ = armed; ekf_ok_ = ekf_ok;
        const bool closed = brake == mav::Brake::SET && brake_ != mav::Brake::SET;
        brake_ = brake;
        if (closed) brake_closed(now);                       // its event can get lost; that it is SET stays in the state
    }
    mav::Brake brake() const { return brake_; }
    // What the gate forwards: since when the chair is told to stand.
    void on_command(float v, float omega, uint64_t now) {
        if (v != 0 || omega != 0) stand_ms_ = 0;
        else if (stand_ms_ == 0) stand_ms_ = now;
    }
    void on_event(mav::Ev e, uint64_t now) {
        using mav::Ev;
        const bool ours = mode_ == Mode::AUTO || mode_ == Mode::ENGAGING;
        switch (e) {
            case Ev::LINK_STALE: case Ev::LINK_DOWN:
                if (ours) enter_estop("autopilot silent", now);
                break;
            case Ev::YIELD_MODE:
                // the brake puts the controller into HOLD, and that looks like somebody's hand
                if (ours && rover_mode_ == mav::HOLD && stood(now)) braked();
                else if (ours) { yield("operator changed the mode"); yield_mode_ms_ = now; }
                break;
            case Ev::RELEASE_NEEDED: brake_closed(now); break;
            case Ev::CONDITION_LOST: if (ours) { acts_.clear(); set(Mode::MANUAL, "position lost or failsafe"); } break;
            case Ev::YIELD_DISARMED: if (ours) yield("disarmed by someone else"); break;
            case Ev::YIELD_STICKS: if (ours) yield("operator sticks"); break;
            case Ev::CMD_HOLD: if (mode_ == Mode::AUTO) { acts_.clear(); set(Mode::MANUAL, "command lost"); } break;
            case Ev::ESTOP: if (mode_ != Mode::ESTOP) { acts_.clear(); set(Mode::ESTOP, "connector e-stop"); } break;
            case Ev::ENGAGE_FAILED: if (mode_ == Mode::ENGAGING) {
                    acts_.clear(); set(Mode::MANUAL, brake_ == mav::Brake::SET ? kBraked : "GUIDED refused"); } break;
            case Ev::DATA_STALE: if (ours) { acts_.clear(); set(Mode::MANUAL, "autopilot data stale"); } break;
            default: break;
        }
    }
    // the connector's answer to an action: "" / "OK" = sent
    void on_mav_reply(MavAct a, const std::string& refuse, uint64_t) {
        if (refuse.empty() || refuse == "OK") return;
        if (mode_ == Mode::ENGAGING && (a == MavAct::ENGAGE || a == MavAct::SET_HOLD)) {
            acts_.clear(); set(Mode::MANUAL, "refused: " + refuse);
        }
        if (mode_ == Mode::ENGAGING && a == MavAct::ARM) last_refuse_ = refuse;   // retried until arm_timeout
    }
    void on_mav_unreachable(MavAct, uint64_t now) {
        if (mode_ == Mode::ENGAGING || mode_ == Mode::AUTO) enter_estop("connector unreachable", now);
    }

    // the next request for the connector, if any (the node sends it and reports the reply)
    bool next_action(MavAct* a) {
        if (acts_.empty()) return false;
        *a = acts_.front(); acts_.pop_front();
        return true;
    }

    void tick(uint64_t now) {
        using mav::Drive; using mav::Link;
        if ((mode_ == Mode::AUTO || mode_ == Mode::ENGAGING) && !fresh(now)) { enter_estop("connector silent", now); return; }
        if (mode_ == Mode::ESTOP && fresh(now) && link_ != Link::DOWN && drive_ != Drive::ESTOP &&
            now - estop_sent_ms_ >= 1000) {
            // the connector did not hear it (it was down, or it restarted): again
            acts_.push_back(MavAct::ESTOP); estop_sent_ms_ = now;
        }
        if (mode_ == Mode::AUTO) {
            const bool driving = drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING;
            // the link to the autopilot is not UP (a restarted connector starts DOWN): e-stop
            if (link_ != Link::UP) { enter_estop(std::string("link ") + mav::to_string(link_), now); return; }
            if (driving) not_driving_ms_ = 0;
            else if (not_driving_ms_ == 0) not_driving_ms_ = now;
            else if (now - not_driving_ms_ > p_.drive_lost_ms) {
                // the explained stops arrive as events (CMD_HOLD, DATA_STALE, YIELD_*); this one is not
                if (drive_ != Drive::ESTOP && (brake_ == mav::Brake::SET || (rover_mode_ == mav::HOLD && stood(now)))) braked();
                else if (drive_ == Drive::YIELDED) yield("connector yielded");
                else if (drive_ == Drive::ESTOP) set(Mode::ESTOP, "connector e-stop");
                else enter_estop("connector stopped driving unexplained", now);
            }
            return;
        }
        if (mode_ != Mode::ENGAGING) return;
        if (now - engage_ms_ > p_.arm_timeout_ms + 2 * p_.step_timeout_ms) { fail("engage timed out", now); return; }
        switch (phase_) {
            case Phase::START:
                if (armed_) { goto_phase(Phase::ENGAGE, now); acts_.push_back(MavAct::ENGAGE); }
                else if (rover_mode_ != mav::HOLD) { goto_phase(Phase::HOLD, now); acts_.push_back(MavAct::SET_HOLD); }
                else goto_phase(Phase::ARM, now);
                break;
            case Phase::HOLD:
                if (rover_mode_ == mav::HOLD) goto_phase(Phase::ARM, now);
                else if (now - phase_ms_ > p_.step_timeout_ms) fail("HOLD not reached", now);
                break;
            case Phase::ARM:
                if (armed_) { goto_phase(Phase::ENGAGE, now); acts_.push_back(MavAct::ENGAGE); }
                else if (now - phase_ms_ > p_.arm_timeout_ms) fail("not armed: " + (last_refuse_.empty() ? std::string("pre-arm checks") : last_refuse_), now);
                else if (last_arm_ms_ == 0 || now - last_arm_ms_ >= p_.arm_retry_ms) { last_arm_ms_ = now; acts_.push_back(MavAct::ARM); }
                break;
            case Phase::ENGAGE:
                if (drive_ == Drive::ACTIVE || drive_ == Drive::ZEROING) { not_driving_ms_ = stand_ms_ = 0; set(Mode::AUTO, "engaged"); }
                else if (now - phase_ms_ > p_.step_timeout_ms) fail("GUIDED not reached", now);
                break;
        }
    }

private:
    enum class Phase : uint8_t { START, HOLD, ARM, ENGAGE };
    // The connector keeps a yield until somebody releases it, and refuses to arm meanwhile; a DISENGAGE does not end it. After the
    // controller's brake there can be one without our OVERRIDE: the brake's report and the HOLD come in either order. In another
    // mode than HOLD somebody has the chair by hand: then it stays.
    bool yield_is_over() const { return drive_ == mav::Drive::YIELDED && rover_mode_ == mav::HOLD; }
    bool fresh(uint64_t now) const { return have_health_ && now - health_ms_ <= p_.health_timeout_ms; }
    void set(Mode m, std::string why) { mode_ = m; reason_ = std::move(why); }
    void goto_phase(Phase p, uint64_t now) { phase_ = p; phase_ms_ = now; }
    void fail(const std::string& why, uint64_t) {
        // leave the chair standing: HOLD, our claim dropped; it stays armed or not as it is
        acts_.clear(); acts_.push_back(MavAct::DISENGAGE); set(Mode::MANUAL, why);
    }
    // It stands because it was told to, for as long as it takes the controller to close the brake.
    bool stood(uint64_t now) const { return mode_ == Mode::AUTO && stand_ms_ && now - stand_ms_ >= p_.stand_ms; }
    void braked() {
        acts_.clear();
        // should the connector still drive, it must not go on sending; otherwise this changes nothing
        if (drive_ == mav::Drive::ACTIVE || drive_ == mav::Drive::ZEROING || drive_ == mav::Drive::ENGAGING) acts_.push_back(MavAct::DISENGAGE);
        set(Mode::MANUAL, kBraked);
    }
    void brake_closed(uint64_t now) {
        if (mode_ == Mode::AUTO || mode_ == Mode::ENGAGING) braked();
        // the change to HOLD came first and was taken for a person's
        else if (mode_ == Mode::OVERRIDE && rover_mode_ == mav::HOLD && yield_mode_ms_ && now - yield_mode_ms_ <= p_.brake_near_ms) braked();
    }
    void yield(const std::string& why) { yield_mode_ms_ = 0; acts_.clear(); set(Mode::OVERRIDE, why); }
    void enter_estop(const std::string& why, uint64_t now) {
        acts_.clear(); acts_.push_back(MavAct::ESTOP); estop_sent_ms_ = now;
        set(Mode::ESTOP, why);
    }

    static constexpr const char* kBraked = "parking brake: release it, then engage";
    ArbiterParams p_;
    Mode mode_ = Mode::MANUAL;
    std::string reason_ = "boot", last_refuse_;
    std::deque<MavAct> acts_;
    Phase phase_ = Phase::START;
    uint64_t phase_ms_ = 0, engage_ms_ = 0, last_arm_ms_ = 0, health_ms_ = 0, not_driving_ms_ = 0, estop_sent_ms_ = 0;
    uint64_t stand_ms_ = 0, yield_mode_ms_ = 0;
    bool have_health_ = false, armed_ = false, ekf_ok_ = false;
    mav::Link link_ = mav::Link::DOWN;
    mav::Drive drive_ = mav::Drive::IDLE;
    mav::Brake brake_ = mav::Brake::UNKNOWN;
    uint32_t rover_mode_ = mav::INITIALISING;
};

}  // namespace wc
