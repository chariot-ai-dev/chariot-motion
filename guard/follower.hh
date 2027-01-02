// follower.hh: a plan in space and time -> the command for now (CH-DES-010). Pure: no clock, no allocation.
// It follows by way: cut to less than the plan's speed it keeps the plan's bend, not its turn rate.
// The chair turns about its rear axle's middle; the command is that point's speed and the turn rate, backwards too.
#pragma once
#include <cstdint>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace guard {

struct FollowSettings {
    float period = 0.02f;                  // s, when step() is called for the first time; afterwards it is measured
    float k_along = 1.0f;                  // 1/s: how fast a place behind or ahead of the plan is made up
    float k_across = 4.0f;                 // 1/m2: turn per metre beside the way
    float k_heading = 4.0f;                // 1/m: turn per rad off its direction
    float lag = 0.12f;                     // s: how far the chair's speed runs behind a command that rises or falls, after brake_delay
    float k_end = 2.5f;                    // 1/s: speed per metre left, the last piece
    float near = 0.01f;                    // m: so near to the end of the way it stands
};

class Follower {
public:
    explicit Follower(const FollowSettings& s = {}) : s_(s) {}

    // v, w: what to send now. true: along the plan's way. false: along its way to stop, or a plain stop when there is none
    // that can be used: no plan, older than plan_age_max, from another epoch or the future, not good, refused, or the pose
    // is too old or nonsense. v, w are valid in both cases.
    bool step(uint64_t now_ns, const chair::PoseAt& pose, const chair::Plan& plan, float& v, float& w);

    // The last check said no to the plan with this seq: its way is not taken any more, a newer plan's is.
    void refuse(uint32_t plan_seq) { refused_ = plan_seq; has_refused_ = true; }
    // What really left, when it was not what step() said: the rates start from there.
    // coming: not a command but the speed the chair will have when the next one takes effect, after a full stop.
    void sent(float v, float w, bool coming = false) { v_ = v; w_ = w; coming_ = coming; }
    void reset() { v_ = w_ = 0; coming_ = false; last_ns_ = 0; has_refused_ = false; }
    chair::Reason reason() const { return why_; }      // why not along the way: fault, or none

private:
    FollowSettings s_;
    float v_ = 0, w_ = 0;
    uint64_t last_ns_ = 0;
    uint32_t refused_ = 0;
    bool has_refused_ = false, coming_ = false;
    chair::Reason why_ = chair::Reason::none;
};

}  // namespace guard
