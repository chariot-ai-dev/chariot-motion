// chair_guard.hh: follower, faults and last check in their order: one call, 50 times a second, gives the command that may
// leave. Pure; the node ChairGuard is a thin layer over it, and so is a simulator.
#pragma once
#include <cmath>

#include "guard/faults.hh"
#include "guard/follower.hh"
#include "guard/last_check.hh"

namespace guard {

struct Seen {                              // the newest of everything; what never came stays at its zero and stops the chair
    chair::PoseAt pose; chair::MapView map; chair::Tracks tracks; chair::Nears nears; chair::Plan plan; Views views;
};
struct Out {
    float v = 0, w = 0;                    // to send now. By hand: nothing is to be sent, they are 0
    chair::Check check;                    // what the last check says: of the follower's command, or by hand of how the chair moves
    Cap cap;
    bool on_way = false;                   // along the plan's way, not its way to stop
    float share = 1;                       // of the follower's command that passed; 0: none
};

class ChairGuard {
public:
    ChairGuard() = default;
    ChairGuard(const CheckSettings& c, const FollowSettings& f, const FaultSettings& e) : check_(c), follow_(f), faults_(e) {}

    Out step(uint64_t now_ns, const Seen& s, bool by_hand) {
        Out o;
        if (by_hand) {
            // a warning only: how it moves now, and a stop after it. Nothing of the last ride is carried into the next
            follow_.reset(); faults_.start();
            o.check = check_.check(now_ns, s.pose, s.map, s.tracks, s.nears, s.pose.v, s.pose.w, true);
            o.cap.v = float(chair::num::speed_max);
            return o;
        }
        float v = 0, w = 0;
        o.on_way = follow_.step(now_ns, s.pose, s.plan, v, w);
        // the way must be seen for the command it wants; the chair stands for a fault until somebody starts it again
        o.cap = faults_.step(now_ns, s.pose, s.map.t_ns, s.map.epoch, s.views, s.tracks.t_ns, s.tracks.epoch, v, w);
        if (std::fabs(v) > o.cap.v) { const float k = o.cap.v / std::fabs(v); v *= k; w *= k; }
        if (o.cap.v <= 0) v = w = 0;
        o.check = check_.look(now_ns, s.pose, s.map, s.tracks, s.nears, v, w);
        if (o.check.result != chair::CheckResult::passed) {
            o.share = 0;
            // Slower along the same curve, before it stops: in a crowd most refusals are a few centimetres of stopping way.
            if (o.check.reason != chair::Reason::fault && (v != 0 || w != 0))
                for (const float k : {0.75f, 0.5f, 0.25f}) {
                    if (std::fabs(v) * k < 0.05f && std::fabs(w) * k < 0.05f) break;
                    if (check_.look(now_ns, s.pose, s.map, s.tracks, s.nears, k * v, k * w).result == chair::CheckResult::passed) { o.share = k; break; }
                }
            v *= o.share; w *= o.share;
        }
        check_.sent(now_ns, v, w); follow_.sent(v, w);
        o.v = v; o.w = w;
        return o;
    }

private:
    LastCheck check_;
    Follower follow_;
    FaultHandler faults_;
};

}  // namespace guard
