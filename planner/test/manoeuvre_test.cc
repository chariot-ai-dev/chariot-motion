// Tight corners and parking, driven to the end in drawn worlds. Slower than planner_test: the search is the work.
#include <random>

#include "planner/test/world.hh"
#include "test/check.hh"

using namespace world;
using chair::Command;
using planner::Planner;
using planner::Why;

namespace {
const auto shut = [](const Cell& c) { return c.cls == Cls::wall; };
struct Ran { bool there = false; double t = 0, least = 1, fast_back = 0; int turns = 0, searches = 0; double off = 9, askew = 9; };

Ran run(World& w, double most, const chair::Pose2* pose) {
    Planner p; Ran r;
    int was = 0;
    for (; r.t < most; r.t += 0.1) {
        w.step(p);
        r.searches += p.trace().manoeuvres && w.plan.result != chair::PlanResult::good;
        const int now = w.pose.v > 0.02f ? 1 : w.pose.v < -0.02f ? -1 : 0;
        if (now && was && now != was) ++r.turns;
        if (now) { was = now; r.least = std::min(r.least, w.room(shut)); }
        if (p.trace().why == Why::arrived && w.pose.v == 0) { r.there = true; break; }
    }
    if (pose) { r.off = std::hypot(w.pose.p.x - pose->x, w.pose.p.y - pose->y); r.askew = std::abs(chair::wrap(w.pose.p.heading - pose->heading)) * 57.3; }
    return r;
}
const struct { const char* how; chair::Pose2 from, to; } cases[] = {
    {"nose", {0, 0, 0}, {3.0, 1.35, chair::kPi / 2}}, {"back", {0, 0, 0}, {3.0, 2.05, -chair::kPi / 2}}, {"side", {0, -0.3, 0}, {2.7, 1.35, 0}}};
// a passage 2.6 m wide and a bay in its left wall: 1.2 m wide and 1.4 m deep, or 2.6 m long and 1.05 m deep
std::function<Cell(double, double)> bay(bool side) {
    return [=](double x, double y) {
        const bool way = y > -1.6 && y < 0.95, in = side ? std::abs(x - 3.05) < 1.3 && y > 0 && y < 2.0 : std::abs(x - 3.0) < 0.6 && y > 0 && y < 2.4;
        return way || in ? Cell{} : wall();
    };
}
}  // namespace

TEST(a_corner) {
    for (double wide : {1.8, 1.6, 1.5, 1.4, 1.3, 1.15}) {
        World w;                                // along x, then up along y
        w.ground = [=](double x, double y) { return (std::abs(y) < wide / 2 && x < 5 + wide / 2) || (std::abs(x - 5) < wide / 2 && y > -wide / 2) ? Cell{} : wall(); };
        w.at(1, 0, 0); w.to(5, 5);
        const Ran r = run(w, 60, nullptr);
        std::printf("  %.2f m wide: %s, %.1f s, %d changes of direction, %d steps of search, least %.2f m; at (%.2f, %.2f)\n", wide, r.there ? "there" : "NOT there", r.t, r.turns, r.searches, r.least, w.pose.p.x, w.pose.p.y);
        CHECK(r.there || wide < 1.2);
        CHECK(r.least > 0.0);
    }
}
TEST(parks) {
    for (const auto& c : cases) {
        World w;
        const bool side = c.how[0] == 's';
        w.ground = bay(side);
        w.at(c.from.x, c.from.y, c.from.heading);
        w.permit.command = Command::park; w.permit.has_goal = true; w.permit.goal = c.to;
        const Ran r = run(w, 150, &c.to);
        std::printf("  %s: %s, %.1f s, %d changes of direction, %d steps of search, least %.2f m, off by %.3f m and %.1f degrees\n", c.how, r.there ? "there" : "NOT there", r.t, r.turns, r.searches, r.least, r.off, r.askew);
        CHECK(r.there);
        CHECK(r.off < 0.04); CHECK(r.askew < 2.5); CHECK(r.least > 0.01);
        CHECK(w.fastest < num::speed_creep + 0.01);
    }
}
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
TEST(corrects) {
    World w;                                    // it stands 8 cm beside and 5 degrees askew
    w.ground = [](double x, double y) { return std::abs(y) < 0.6 || x > 1.3 ? Cell{} : wall(); };
    const chair::Pose2 to{0, 0, 0};
    w.at(0.02, 0.08, 0.09); w.permit.command = Command::park; w.permit.leg = 1; w.permit.has_goal = true; w.permit.goal = to;
    const Ran r = run(w, 60, &to);
    std::printf("  %s, %.1f s, %d changes of direction, off by %.3f m and %.1f degrees\n", r.there ? "there" : "NOT there", r.t, r.turns, r.off, r.askew);
    CHECK(r.there); CHECK(r.off < 0.04); CHECK(r.askew < 2.5);
}
TEST(too_narrow_is_said) {                      // the side bay 0.15 m less deep: the casters would swing nearer to the wall than the last check allows
    World w;
    w.ground = [](double x, double y) { return (y > -1.6 && y < 0.95) || (std::abs(x - 3.05) < 1.3 && y > 0 && y < 1.85) ? Cell{} : wall(); };
    w.at(0, -0.3, 0); w.permit.command = Command::park; w.permit.has_goal = true; w.permit.goal = {2.7, 1.35, 0};
    Planner p;
    for (int i = 0; i < 20; ++i) w.step(p);
    CHECK(w.pose.p.x == 0 && p.trace().why == Why::no_room && w.plan.result == chair::PlanResult::fail && !w.plan.n_way);
}
TEST(no_place_no_way) {
    World w;
    w.ground = [](double x, double y) { return std::abs(y) < 1.3 && x < 2 ? Cell{} : wall(); };
    w.at(0, 0, 0); w.permit.command = Command::park; w.permit.has_goal = true; w.permit.goal = {3, 0, 0};       // in the wall
    Planner p;
    for (int i = 0; i < 20; ++i) w.step(p);
    CHECK(w.pose.p.x == 0 && p.trace().why == Why::no_room && w.plan.result == chair::PlanResult::fail);
    w.permit.leg = 4; w.permit.goal = {0.5, 0, 0};                                  // no fourth correction
    for (int i = 0; i < 20; ++i) w.step(p);
    CHECK(w.pose.p.x == 0);
}
CHECK_MAIN()
