// Tight corners and parking, driven to the end in drawn worlds. Slower than planner_test: the search is the work.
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
    struct { const char* how; chair::Pose2 from, to; } cases[] = {
        {"nose", {0, 0, 0}, {3.0, 1.35, chair::kPi / 2}}, {"back", {0, 0, 0}, {3.0, 2.05, -chair::kPi / 2}}, {"side", {0, -0.3, 0}, {2.7, 1.35, 0}}};
    for (const auto& c : cases) {
        World w;
        const bool side = c.how[0] == 's';
        w.ground = [=](double x, double y) {    // a passage 2.6 m wide and a bay in its left wall: 1.2 m wide and 1.4 m deep, or 2.6 m long and 1.05 m deep
            const bool way = y > -1.6 && y < 0.95, bay = side ? std::abs(x - 3.05) < 1.3 && y > 0 && y < 2.0 : std::abs(x - 3.0) < 0.6 && y > 0 && y < 2.4;
            return way || bay ? Cell{} : wall();
        };
        w.at(c.from.x, c.from.y, c.from.heading);
        w.permit.command = Command::park; w.permit.has_goal = true; w.permit.goal = c.to;
        const Ran r = run(w, 150, &c.to);
        std::printf("  %s: %s, %.1f s, %d changes of direction, %d steps of search, least %.2f m, off by %.3f m and %.1f degrees\n", c.how, r.there ? "there" : "NOT there", r.t, r.turns, r.searches, r.least, r.off, r.askew);
        CHECK(r.there);
        CHECK(r.off < 0.04); CHECK(r.askew < 2.5); CHECK(r.least > 0.01);
        CHECK(w.fastest < num::speed_creep + 0.01);
    }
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
