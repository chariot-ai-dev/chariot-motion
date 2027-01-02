#include "guard/engage.hh"

#include "test/check.hh"

using namespace guard;
using chair::Command;

namespace {
constexpr uint64_t kMs = 1'000'000ull;
struct W {                                                               // the rules, the guard, and an arbiter that does what it is asked
    Engage e; uint64_t now = 50'000 * kMs; chair::Permit p; Drives drives = Drives::no; bool rules = true, deaf = false, refuses = false;
    int engages = 0, disengages = 0;
    W() { p.valid_ms = 500; p.v_max = 0.8f; say(Command::wait, 4); }
    void say(Command c, uint32_t g) { p.command = c; p.generation = g; }
    void run(int ms) {
        for (int t = 0; t < ms; t += 20) {
            now += 20 * kMs; if (rules && t % 100 == 0) { p.t_ns = now - 10 * kMs; ++p.seq; }
            const Ask a = e.step(now, p, drives);
            engages += a == Ask::engage; disengages += a == Ask::disengage;
            if (drives == Drives::begins) drives = Drives::self;
            if (a == Ask::engage && !deaf && !refuses) drives = Drives::begins;
            if (a == Ask::disengage && !deaf) drives = Drives::no;
        }
    }
    void start(uint32_t g = 5) { run(200); say(Command::go, g); run(1000); }
};
}  // namespace

TEST(a_new_generation_that_moves_engages_once) {
    W w; w.run(1000); CHECK_EQ(w.engages, 0); CHECK_EQ(w.disengages, 0);
    w.say(Command::go, 5); w.run(3000); CHECK_EQ(w.engages, 1); CHECK_EQ(w.disengages, 0); CHECK(w.drives == Drives::self); CHECK(w.e.on());
    w.say(Command::park, 6); w.run(1000); CHECK_EQ(w.engages, 1);          // another goal while it drives
}

TEST(every_command_that_moves_and_no_other) {
    for (int c = 0; c <= int(Command::hand_over); ++c) {
        W w; w.start(4); w.say(Command(c), 5); w.run(500);
        const bool moves = c != int(Command::stop) && c != int(Command::wait) && c != int(Command::hand_over);
        CHECK_EQ(w.engages, int(moves));
    }
    W w; w.run(200); w.say(Command::go, 5); w.p.v_max = 0; w.run(500); CHECK_EQ(w.engages, 0);
    w.p.v_max = NAN; w.run(500); CHECK_EQ(w.engages, 0); w.say(Command(77), 6); w.p.v_max = 1; w.run(500); CHECK_EQ(w.engages, 0);
}

TEST(waiting_and_stopping_keep_it) {
    W w; w.start(); w.say(Command::wait, 5); w.run(4000); w.say(Command::stop, 5); w.run(20000); w.say(Command::go, 5); w.run(1000);
    CHECK_EQ(w.engages, 1); CHECK_EQ(w.disengages, 0); CHECK(w.drives == Drives::self);
}

TEST(hand_over_ends_it_and_only_a_new_generation_begins_again) {
    W w; w.start(); w.say(Command::hand_over, 5); w.run(500); CHECK_EQ(w.disengages, 1); CHECK(w.drives == Drives::no);
    w.say(Command::go, 5); w.run(3000); CHECK_EQ(w.engages, 1);
    w.say(Command::go, 6); w.run(500); CHECK_EQ(w.engages, 2); CHECK(w.drives == Drives::self);
}

TEST(no_fresh_permission_ends_it) {
    W w; w.start(); w.rules = false; w.run(400); CHECK_EQ(w.disengages, 0);                    // one or two that are late
    w.run(900); CHECK_EQ(w.disengages, 1); CHECK(w.drives == Drives::no);
    w.rules = true; w.run(2000); CHECK_EQ(w.engages, 1); w.say(Command::go, 6); w.run(500); CHECK_EQ(w.engages, 2);
    W s; s.start(); s.p.valid_ms = 0; s.run(1200); CHECK_EQ(s.disengages, 1);                   // it says itself that it is not valid
    W f; f.start(); f.rules = false; f.p.t_ns = f.now + 60'000 * kMs; f.run(1200); CHECK_EQ(f.disengages, 1);   // from the future
}

TEST(a_disengage_that_was_not_heard_is_said_again) {
    W w; w.start(); w.deaf = true; w.say(Command::hand_over, 5); w.run(1000); CHECK(w.disengages >= 4); CHECK(w.disengages <= 6); CHECK(w.drives == Drives::self);
    w.deaf = false; w.run(400); CHECK(w.drives == Drives::no); const int n = w.disengages; w.run(2000); CHECK_EQ(w.disengages, n);
}

TEST(what_somebody_or_the_brake_ended_does_not_begin_again) {
    W w; w.start(); w.drives = Drives::no; w.run(3000); CHECK_EQ(w.engages, 1); CHECK_EQ(w.disengages, 0);      // stick, brake, e-stop: the permission still says go
    w.say(Command::go, 6); w.run(500); CHECK_EQ(w.engages, 2);
}

TEST(a_refusal_is_not_tried_again) {
    W w; w.refuses = true; w.start(); w.run(3000); CHECK_EQ(w.engages, 1); CHECK(!w.e.on()); w.refuses = false; w.run(1000); CHECK_EQ(w.engages, 1);
    w.say(Command::go, 6); w.run(500); CHECK_EQ(w.engages, 2);
}

TEST(this_program_started_again) {
    W w; w.start(); w.e = Engage{}; w.run(3000);                         // the arbiter still drives, and the permission still says go
    CHECK_EQ(w.engages, 1); CHECK_EQ(w.disengages, 1); CHECK(w.drives == Drives::no);
    w.say(Command::go, 6); w.run(500); CHECK_EQ(w.engages, 2);
}

TEST(the_rules_started_again) {
    W w; w.start(50); w.rules = false; w.run(200); w.rules = true; w.say(Command::go, 1); w.run(2000);
    CHECK_EQ(w.engages, 1); CHECK_EQ(w.disengages, 1); w.say(Command::go, 2); w.run(500); CHECK_EQ(w.engages, 2);
}

TEST(the_arbiter_started_again_or_silent) {
    W w; w.start(); w.drives = Drives::unknown; w.run(200); CHECK(!w.e.on()); w.drives = Drives::no; w.run(3000); CHECK_EQ(w.engages, 1);
    w.say(Command::go, 6); w.run(500); CHECK_EQ(w.engages, 2);
    W s; s.start(); s.drives = Drives::unknown; s.run(200); s.drives = Drives::self; s.run(500); CHECK_EQ(s.disengages, 1); CHECK(s.drives == Drives::no);   // it was only silent: what ended, ends
}

TEST(the_same_while_nothing_was_ever_heard) { W w; w.rules = false; w.p.t_ns = 0; w.say(Command::go, 9); w.run(5000); CHECK_EQ(w.engages, 0); CHECK_EQ(w.disengages, 0); }

CHECK_MAIN()
