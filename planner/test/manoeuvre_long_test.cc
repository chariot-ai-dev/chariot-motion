// What goes wrong on the way, from many places: stopped half way, something lies in the place, late steps. Long: some minutes on a busy machine.
#include <random>

#include "planner/test/bays.hh"
#include "test/check.hh"

using namespace world;
using namespace bays;
using chair::Command;
using planner::Planner;
using planner::Why;

namespace {
const auto shut = [](const Cell& c) { return c.cls == Cls::wall; };
}  // namespace

TEST(goes_on_from_half_way) {                   // a brake closed on the way in, the chair came to stand a little beside its leg, and all is looked for again from there
    for (const auto& c : cases) {
        int there = 0, back = 0, n = 0; double longest = 0;
        for (int stop = 20; stop <= 240; stop += 20) {
            World w; Planner p;
            w.ground = bay(c.how[0] == 's');
            w.at(c.from.x, c.from.y, c.from.heading);
            w.permit.command = Command::park; w.permit.has_goal = true; w.permit.goal = c.to;
            int i = 0;
            for (; i < stop && p.trace().why != Why::arrived; ++i) w.step(p);
            if (p.trace().why == Why::arrived) break;
            const int k = n++;
            w.at(w.pose.p.x + 0.02 * (k % 3 - 1), w.pose.p.y + 0.02 * ((k / 3) % 3 - 1), w.pose.p.heading + 0.03 * (k % 2 ? 1 : -1));
            if (w.room(shut) < 0.05) continue;
            ++w.permit.generation;
            bool none = false; double waits = 0;
            for (i = 0; i < 1500 && p.trace().why != Why::arrived; ++i) {
                w.step(p);
                waits += p.trace().why == Why::searching ? 0.1 : 0;
                if (p.trace().why == Why::no_room) { none = true; break; }
            }
            longest = std::max(longest, waits);
            const bool in = p.trace().why == Why::arrived && std::hypot(w.pose.p.x - c.to.x, w.pose.p.y - c.to.y) < 0.04;
            there += in; back += none;
            if (!in) std::printf("    from (%.2f, %.2f, %.2f): %s\n", w.pose.p.x, w.pose.p.y, w.pose.p.heading, none ? "no room" : "not there");
            CHECK(in);
        }
        std::printf("  %s: %d of %d places half way, %d without a way, searched %.1f s at most\n", c.how, there, n, back, longest);
    }
}
TEST(out_again_the_way_it_came) {               // half way in something lies in the place: out again. It is taken away: in after all. It stays: no room, and never "arrived"
    for (const bool stays : {false, true}) for (const auto& c : cases) {
        World w; Planner p;
        const auto place = bay(c.how[0] == 's');
        bool lies = false;
        w.ground = [&](double x, double y) { return lies && std::hypot(x - c.to.x, y - c.to.y) < 0.15 ? wall() : place(x, y); };
        w.at(c.from.x, c.from.y, c.from.heading);
        w.permit.command = Command::park; w.permit.has_goal = true; w.permit.goal = c.to;
        const auto far = [&] { return std::hypot(w.pose.p.x - c.to.x, w.pose.p.y - c.to.y); };
        int i = 0;
        for (; i < 400 && far() > 1.3; ++i) w.step(p);
        const double near = far();
        lies = true; ++w.permit.generation;
        double out = 0; bool wrong = false;
        for (i = 0; i < 900; ++i) {
            w.step(p);
            out = std::max(out, far());
            if (!stays && out > near + 0.8) lies = false;
            const Why why = p.trace().why;
            wrong = wrong || (why == Why::arrived && far() > 0.1);
            if (why == Why::arrived || (why == Why::no_room && stays)) break;
        }
        std::printf("  %s, it %s: from %.2f m out to %.2f m, then %s\n", c.how, stays ? "stays" : "goes", near, out, p.trace().why == Why::arrived ? "in" : p.trace().why == Why::no_room ? "no room" : "?");
        CHECK(!wrong); CHECK(out > near + 0.5);
        CHECK(stays ? p.trace().why == Why::no_room : p.trace().why == Why::arrived && far() < 0.04);
    }
}
TEST(a_corner_from_many_places) {               // 1.3 m wide; one step in twenty too late
    int there = 0, n = 0; double longest = 0;
    for (; n < 8; ++n) {
        World w; Planner p; std::mt19937 g(unsigned(n) + 1);
        w.ground = [](double x, double y) { return (std::abs(y) < 0.65 && x < 5.65) || (std::abs(x - 5) < 0.65 && y > -0.65) ? Cell{} : wall(); };
        w.at(2, 0.015 * (n - 4), 0.01 * (n % 3 - 1)); w.to(5, 5);
        int i = 0;
        for (; i < 1000 && p.trace().why != Why::arrived; ++i) { w.late = g() % 20 == 0; w.step(p); }
        there += p.trace().why == Why::arrived; longest = std::max(longest, 0.1 * i);
    }
    std::printf("  %d of %d there, the longest %.0f s\n", there, n, longest);
    CHECK(there == n);
}

CHECK_MAIN()
