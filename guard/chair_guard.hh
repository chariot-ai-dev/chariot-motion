// chair_guard.hh: follower, faults and last check in their order: one call gives the command that may leave. Pure; the node
// ChairGuard is a thin layer over it, and so is a simulator.
//
// What it expects of its caller:
//  - step() every 20 ms (CheckSettings::hold), by the clock of all stamps (CLOCK_MONOTONIC, never 0). Later: the command before
//    it lasted longer than was looked at.
//  - what it returns is sent, every time and at once, also 0, 0: the next look counts on it. It takes effect brake_delay
//    later at most: the whole way to the wheels lies in that, not only the controller's part.
//  - `seen` is the newest of each: the pose no older than pose_age_max, map and tracks view_age_stop; the map's planes stay
//    readable during the call. A list that is empty and fresh says "nobody"; one that never came stops the chair.
//  - by_hand while nobody told it to drive: it only warns, returns 0, 0, and forgets the last ride and its fault.
//
// A refused command is not a refused ride. Along the same curve the fastest passes that the last check lets through, down to
// braking with decel_sure; that, too, refused, or a person nearer than person_stop: a full stop, and the follower goes on from the speed the chair then really has.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "guard/faults.hh"
#include "guard/follower.hh"
#include "guard/last_check.hh"

namespace guard {

struct Seen {                              // the newest of everything; what never came stays at its zero and stops the chair
    chair::PoseAt pose; chair::MapView map; chair::Tracks tracks; chair::Nears nears; chair::Plan plan; Views views;
    chair::Permit permit;                  // only to know whether it parks (CheckSettings::tight_parking): none or an old one: it does not
};
struct Out {
    float v = 0, w = 0;                    // to send now. By hand: nothing is to be sent, they are 0
    chair::Check check;                    // what the last check says: of the follower's command, or by hand of how the chair moves
    Cap cap;
    bool on_way = false;                   // along the plan's way, not its way to stop
    float share = 1;                       // of the follower's command that passed; 0: none
    float asked_v = 0, asked_w = 0;        // the follower's command, slower if a fault says so
};

class ChairGuard {
public:
    ChairGuard() = default;
    ChairGuard(const CheckSettings& c, const FollowSettings& f, const FaultSettings& e) : check_(c), follow_(f), faults_(e) {}

    Out step(uint64_t now_ns, const Seen& s, bool by_hand) {
        Out o;
        if (by_hand) {
            // a warning only: how it moves now, and a stop after it. Nothing of the last ride is carried into the next
            follow_.reset(); faults_.start(); none_since_ = 0; was_v_ = was_w_ = 0;
            o.check = check_.check(now_ns, s.pose, s.map, s.tracks, s.nears, s.pose.v, s.pose.w, true);
            o.cap.v = float(chair::num::speed_max);
            return o;
        }
        float v = 0, w = 0;
        o.on_way = follow_.step(now_ns, s.pose, s.plan, v, w);
        // the way must be seen for the command it wants; the chair stands for a fault until somebody starts it again
        const bool parks = s.permit.command == chair::Command::park && s.permit.fresh(now_ns);
        o.cap = faults_.step(now_ns, s.pose, s.map.t_ns, s.map.epoch, s.views, s.tracks.t_ns, s.tracks.epoch, v, w);
        if (std::fabs(v) > o.cap.v) { const float k = o.cap.v / std::fabs(v); v *= k; w *= k; }
        if (o.cap.v <= 0) v = w = 0;
        const auto asks = [&](float k) { return check_.look(now_ns, s.pose, s.map, s.tracks, s.nears, k * v, k * w, parks); };
        o.asked_v = v; o.asked_w = w;
        o.check = asks(1);
        if (o.check.result != chair::CheckResult::passed) o.share = o.check.reason == chair::Reason::fault || check_.somebody_near() ? 0.0f : softer(asks, v, w);
        v *= o.share; w *= o.share;
        check_.sent(now_ns, v, w);
        // After a softer one, too, it goes on from the speed it has: a command far below that is there to brake.
        LastCheck::Speed is{v, w};
        if (o.share < 1) { is = check_.coming(now_ns, s.pose); if (std::fabs(is.v) < std::fabs(v)) is = {v, w}; }
        follow_.sent(is.v, is.w); was_v_ = is.v; was_w_ = is.w;
        if (o.share > 0) none_since_ = 0;
        else {
            // the same plan refused to the last for longer than the next one takes: its way to stop
            if (!none_since_ || s.plan.seq != none_plan_) { none_since_ = now_ns; none_plan_ = s.plan.seq; }
            else if (now_ns - none_since_ > kNextPlan) follow_.refuse(s.plan.seq);
        }
        o.v = v; o.w = w;
        return o;
    }

private:
    static constexpr uint64_t kNextPlan = uint64_t(chair::num::solve_time_max * 1e9);

    // The greatest share of v, w that passes, 0: none. Softest first: a stop as it is planned, then the hardest one assumed, then
    // anything down to standing: a wheel follows a falling command late, so a lower one brakes harder.
    template <class Asks> float softer(Asks&& asks, float v, float w) const {
        const bool spot = std::fabs(v) < 0.02f;                          // it turns where it stands
        const float all = spot ? std::fabs(w) : std::fabs(v), was = spot ? std::fabs(was_w_) : std::fabs(was_v_), dt = check_.settings().hold;
        if (all < kLeast) return 0;
        const auto less = [&](double rate) { return std::max(0.0f, was - float(rate) * dt) / all; };
        float no = 1, yes = 0;
        for (const float k : {less(spot ? chair::num::turn_accel_max / 2 : chair::num::decel_comfort), less(spot ? chair::num::turn_accel_max : chair::num::decel_sure)}) {
            if (k >= no || k * all < kLeast) continue;
            if (asks(k).result == chair::CheckResult::passed) { yes = k; break; }
            no = k;
        }
        // Where not even a stop passes nothing slower does: then stand, and do not look for it.
        if (yes == 0 && asks(0).result != chair::CheckResult::passed) return 0;
        for (int i = 0; i < 5 && (no - yes) * all > 0.004f; ++i) {
            const float k = (yes + no) / 2;
            if (k * all < kLeast) break;
            (asks(k).result == chair::CheckResult::passed ? yes : no) = k;
        }
        return yes;
    }

    static constexpr float kLeast = 0.02f;                               // m/s, rad/s: slower is standing
    float was_v_ = 0, was_w_ = 0;                                        // what left last; after a full stop: how fast it will be
    uint64_t none_since_ = 0;
    uint32_t none_plan_ = 0;
    LastCheck check_;
    Follower follow_;
    FaultHandler faults_;
};

}  // namespace guard
