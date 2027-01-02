// engage.hh: when self-driving begins and ends: the rules' permission -> what WcArbiter is asked. Pure; tested in engage_test.cc.
//   ENGAGE     once for a generation: a fresh permission that lets the chair move, of a generation newer than the last one that
//              ended. A person's start makes a new generation; so nothing starts again by itself what somebody, or a fault, ended.
//   DISENGAGE  for hand_over, or without a fresh permission for longer than permit_age_max; said again until the arbiter does it.
// To wait or to stop keeps it: the chair stands, and its controller closes the brake after stand_to_brake,
//   or stand_to_brake_people while the rules say that people are in the way. ESTOP is not asked here.
// What ran before this program or the rules were started again is taken as ended, whatever it was: a newer generation is needed.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace guard {

enum class Ask : uint8_t { none, engage, disengage };
enum class Drives : uint8_t { unknown, no, begins, self };   // what the arbiter says: nothing lately; by hand, overridden or e-stop; engaging; automatic

class Engage {
public:
    // Every tick. drives: the arbiter's newest word, unknown when it is older than it may be.
    Ask step(uint64_t now_ns, const chair::Permit& p, Drives drives) {
        const bool fresh = p.fresh(now_ns) && double(now_ns - p.t_ns) * 1e-9 <= chair::num::permit_age_max;
        if (fresh) {
            // the first one heard, or the rules count from the beginning again: that one is not new
            if (!heard_ || int32_t(p.generation - newest_) < 0) { end(p.generation); heard_ = true; }
            newest_ = p.generation; fresh_ns_ = now_ns;
        }
        const bool lost = !fresh && (!fresh_ns_ || now_ns < fresh_ns_ || double(now_ns - fresh_ns_) * 1e-9 > chair::num::permit_age_max);
        const bool over = (fresh && p.command == chair::Command::hand_over) || lost;
        if (over) end(newest_);

        if (on_) {
            // It reached what was asked for, and now it is not there any more: somebody's hand, the brake, a fault, or the arbiter
            // was started again. Or it never got there.
            const bool there = drives == Drives::begins || drives == Drives::self;
            seen_ = seen_ || there;
            if (!there && (seen_ || now_ns - asked_ns_ > kAnswer)) end(newest_);
        }
        if (on_) return Ask::none;

        if (!over && fresh && moves(p) && heard_ && int32_t(p.generation - ended_) > 0) {
            on_ = true; seen_ = false; asked_ns_ = now_ns;
            return drives == Drives::self || drives == Drives::begins ? Ask::none : Ask::engage;
        }
        // Nothing of ours is going on. Should the arbiter drive, it did not hear the end of it.
        if ((drives == Drives::self || drives == Drives::begins) && (!said_ns_ || now_ns - said_ns_ > kAgain)) { said_ns_ = now_ns; return Ask::disengage; }
        if (drives == Drives::no) said_ns_ = 0;
        return Ask::none;
    }

    bool on() const { return on_; }                          // asked for, and not ended
    uint32_t ended() const { return ended_; }                // a generation newer than this may begin

private:
    static bool moves(const chair::Permit& p) {
        using chair::Command;
        switch (p.command) {
            case Command::go: case Command::slow: case Command::creep: case Command::yield: case Command::detour: case Command::back_up: case Command::follow: case Command::park:
                return std::isfinite(p.v_max) && p.v_max > 0;
            default: return false;
        }
    }
    void end(uint32_t generation) { on_ = seen_ = false; ended_ = generation; }

    static constexpr uint64_t kAnswer = 1000000000, kAgain = 200000000;      // ns: for the arbiter's first word; between two DISENGAGE
    bool heard_ = false, on_ = false, seen_ = false;
    uint32_t newest_ = 0, ended_ = 0;
    uint64_t fresh_ns_ = 0, asked_ns_ = 0, said_ns_ = 0;
};

}  // namespace guard
