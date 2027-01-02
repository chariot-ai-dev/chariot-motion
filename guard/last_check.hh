// last_check.hh: may this command leave? The last look before the wheels (CH-DES-010). Pure: no clock, no allocation.
// It knows no plan, no rule and no word, and shares no code with those who do: it takes the map, the people and the
// near-field sensors, rolls the driving box over the commands still on their way, this one and a full stop after it, and
// says what that would touch.
#pragma once
#include <array>
#include <cstdint>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace guard {

// It refused for want of something to look at, not for what it saw: no slower command helps then.
inline bool blind(chair::Reason r) {
    return r == chair::Reason::fault || r == chair::Reason::no_pose || r == chair::Reason::no_map || r == chair::Reason::no_tracks;
}

struct CheckSettings {                     // only this program needs them; all others are chair/numbers.hh
    float late = 0.02f;                    // s from here to where brake_delay begins: one step of the caller
    float hold = 0.02f;                    // s a command stays before the next check can stop it: the caller's period
    float weak = 0.5f;                     // with this share of decel_sure the hull itself still stays off road, kerb and drop
    float sure_place = 2.0f;               // the box, and person_stop behind it, stays off where a person may be by so many sigmas of the place ...
    float sure_speed = 1.0f;               // ... and of the speed, times the time. They may stop, too: that is not in here
    float keep = 0.8f;                     // a thing nearer than the box already may come down to this share of the distance it had,
                                           // once: a tail that swings when the chair turns away. A person may not
    float clear = 0.1f;                    // from somebody nearer than person_stop it gets away by at least this share of its way
    float tail = 0.15f;                    // s: the last of a stop is softer: no more than speed / tail, so it rolls a little farther
    // Who says that it parks, and creeps: the outline and the casters' circles with park_room round them, cut to the driving box,
    // instead of that box. People keep the box. Off: the owner has not seen it yet.
    bool tight_parking = false;
};

class LastCheck {
public:
    explicit LastCheck(const CheckSettings& s = {}) : s_(s) {}

    // passed: v, w may be sent. stopped: send 0, 0 instead. By hand: passed or warned, never stopped; the reason and the
    // place are then those for which it would have stopped. Remembers what was let through: it is on its way for brake_delay.
    chair::Check check(uint64_t now_ns, const chair::PoseAt&, const chair::MapView&, const chair::Tracks&, const chair::Nears&,
                       float v, float w, bool by_hand, bool parks = false);

    // The same question without consequences, for one who looks for a command that passes. sent() then says which one left.
    chair::Check look(uint64_t now_ns, const chair::PoseAt&, const chair::MapView&, const chair::Tracks&, const chair::Nears&,
                      float v, float w, bool parks = false) const;
    void sent(uint64_t now_ns, float v, float w);
    // The last look found somebody nearer than person_stop.
    bool somebody_near() const { return near_; }
    // How fast it will be when a command of now takes effect: from the pose on, with what was sent since. A pose that is
    // too old or nonsense: 0, 0.
    struct Speed { float v = 0, w = 0; };
    Speed coming(uint64_t now_ns, const chair::PoseAt&) const;

    const CheckSettings& settings() const { return s_; }

private:
    struct Sent { uint64_t t_ns = 0; float v = 0, w = 0; };
    CheckSettings s_;
    // Per kind of ground or thing and side: the room there is now (look() found it), and the most there was since it is less
    // than the box wants. Not by person: they move.
    struct Room { std::array<float, 12> m{}; };
    mutable Room now_;
    mutable bool near_ = false;
    Room most_;
    std::array<Sent, 64> sent_{};          // ring; 64 x 20 ms is far more than pose_age_max + brake_delay
    uint32_t n_sent_ = 0;
};

}  // namespace guard
