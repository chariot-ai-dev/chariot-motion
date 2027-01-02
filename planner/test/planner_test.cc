// The planner in drawn worlds. Each thing that is missing, old, unknown or nonsense has a test: it never gives a way.
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <limits>
#include <new>
#include <random>

#include "planner/test/world.hh"
#include "test/check.hh"

using namespace world;
using chair::Command;
using chair::PlanResult;
using planner::Planner;
using planner::Why;

namespace {
std::atomic<long> taken{0};
double wrap(double a) { return chair::wrap(a); }

// The way to stop is there, begins where the chair is, ends at rest, and can be driven.
bool stop_is_right(const chair::Plan& p, const chair::Pose2& at, double v, double w) {
    if (p.n_stop < 2) return false;
    const auto& a = p.stop[0];
    if (std::hypot(a.x - at.x, a.y - at.y) > 0.02 || std::abs(wrap(a.heading - at.heading)) > 0.02) return false;
    if (a.t != 0 || p.stop[p.n_stop - 1].v != 0 || p.stop[p.n_stop - 1].w != 0) return false;
    double was_v = v, was_w = w;
    for (uint32_t i = 1; i < p.n_stop; ++i) {
        const auto &q = p.stop[i], &r = p.stop[i - 1];
        const double dt = q.t - r.t, d = std::hypot(q.x - r.x, q.y - r.y), m = 0.5 * (q.v + r.v) * dt;
        if (!(dt > 0) || !std::isfinite(q.x + q.y + q.heading + q.v + q.w)) return false;
        if (std::abs(q.v) > std::abs(was_v) + 1e-4 || q.v * v < 0) return false;                 // never faster, never the other way
        if (std::abs(q.v - was_v) > num::decel_sure * dt + 0.01) return false;
        if (i + 1 < p.n_stop && std::abs(q.w - was_w) > num::turn_accel_max * dt + 0.02) return false;
        if (std::abs(d - std::abs(m)) > 0.02 + 0.02 * std::abs(v)) return false;
        was_v = q.v; was_w = q.w;
    }
    return true;
}
bool only_stops(const World& w) { return w.plan.result != PlanResult::good && w.plan.n_way == 0 && stop_is_right(w.plan, w.pose.p, w.pose.v, w.pose.w); }

// A plan that is ready to drive, and then one thing is made wrong.
Why wrong(const std::function<void(World&)>& how, bool* right = nullptr) {
    static Planner* p = nullptr;
    delete p; p = new Planner;
    World w;
    w.at(0, 0, 0, 0.8);
    w.to(6, 0);
    w.look();
    p->step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
    const bool drives = w.plan.result == PlanResult::good && w.plan.n_way > 2 && stop_is_right(w.plan, w.pose.p, 0.8, 0);
    CHECK(drives);
    how(w);
    p->step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
    const bool stops = w.plan.result != PlanResult::good && w.plan.n_way == 0 && w.plan.n_stop > 1 && w.plan.stop[w.plan.n_stop - 1].v == 0;
    bool finite = true;
    for (uint32_t i = 0; i < w.plan.n_stop; ++i) finite = finite && std::isfinite(w.plan.stop[i].x + w.plan.stop[i].y + w.plan.stop[i].heading + w.plan.stop[i].v);
    CHECK(stops); CHECK(finite);
    if (right) *right = stops;
    return p->trace().why;
}
const auto thing = [](const Cell& c) { return c.cls == Cls::wall; };
const auto edge = [](const Cell& c) { return c.age == 255 || (c.cls == Cls::floor && c.use != Use::sidewalk); };
constexpr float NaN = std::numeric_limits<float>::quiet_NaN();
}  // namespace

void* operator new(size_t n) { ++taken; if (void* p = std::malloc(n)) return p; throw std::bad_alloc(); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete(void* p, size_t) noexcept { std::free(p); }

TEST(no_permission_is_a_stop) {
    CHECK(wrong([](World& w) { w.permit.t_ns = 0; }) == Why::permit);
    CHECK(wrong([](World& w) { w.permit.t_ns = w.now - 600 * kMs; w.permit.valid_ms = 5000; }) == Why::permit);
    CHECK(wrong([](World& w) { w.permit.t_ns = w.now - 200 * kMs; w.permit.valid_ms = 100; }) == Why::permit);
    CHECK(wrong([](World& w) { w.permit.t_ns = w.now + 50 * kMs; }) == Why::permit);
    CHECK(wrong([](World& w) { w.permit = {}; }) == Why::permit);
    CHECK(wrong([](World& w) { w.permit.generation = 0; }) == Why::old_generation);
    for (Command c : {Command::stop, Command::wait, Command::hand_over}) CHECK(wrong([&](World& w) { w.permit.command = c; }) == Why::asked);
    CHECK(wrong([](World& w) { w.permit.command = Command(77); }) == Why::asked);
    CHECK(wrong([](World& w) { w.permit.v_max = 0; }) == Why::asked);
    CHECK(wrong([](World& w) { w.permit.v_max = NaN; }) == Why::asked);
    CHECK(wrong([](World& w) { w.permit.v_max = -1; }) == Why::asked);
    CHECK(wrong([](World& w) { w.permit.has_goal = false; }) == Why::no_goal);
    CHECK(wrong([](World& w) { w.permit.goal.x = NaN; }) == Why::no_goal);
    CHECK(wrong([](World& w) { w.permit.goal = {0.2, 0, 0}; w.pose.v = 0; }) == Why::arrived);
}
TEST(a_bad_pose_is_a_stop) {
    CHECK(wrong([](World& w) { w.pose.t_ns = 0; }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose.t_ns = w.now - 250 * kMs; }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose.t_ns = w.now + 50 * kMs; }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose.p.x = NaN; }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose.v = NaN; }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose.w = std::numeric_limits<float>::infinity(); }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose = {}; }) == Why::pose);
    CHECK(wrong([](World& w) { w.pose.epoch = 8; }) == Why::map);                                // the map is still of the other frame
}
TEST(a_bad_map_is_a_stop) {
    CHECK(wrong([](World& w) { w.map = {}; }) == Why::map);
    CHECK(wrong([](World& w) { w.map.t_ns = w.now - 700 * kMs; }) == Why::map);
    CHECK(wrong([](World& w) { w.map.t_ns = w.now + 50 * kMs; }) == Why::map);
    CHECK(wrong([](World& w) { w.map.epoch = 6; }) == Why::map);
    CHECK(wrong([](World& w) { w.map.pose.x = NaN; }) == Why::map);
    CHECK(wrong([](World& w) { w.map.pose.x = 100; }) == Why::map);                              // the chair is not on it
    CHECK(wrong([](World& w) { std::fill(w.age.begin(), w.age.end(), 255); }) == Why::view_old);
    CHECK(wrong([](World& w) { std::fill(w.age.begin(), w.age.end(), 20); }) == Why::view_old);  // all of it a second old
    CHECK(wrong([](World& w) { std::fill(w.cls.begin(), w.cls.end(), 0); }) != Why::none);
    CHECK(wrong([](World& w) { std::fill(w.cls.begin(), w.cls.end(), 99); }) != Why::none);
    CHECK(wrong([](World& w) { std::fill(w.use.begin(), w.use.end(), 0); }) != Why::none);
    CHECK(wrong([](World& w) { std::fill(w.use.begin(), w.use.end(), 200); }) != Why::none);
    CHECK(wrong([](World& w) { std::fill(w.use.begin(), w.use.end(), uint8_t(Use::road)); }) != Why::none);
}
TEST(nobody_said_who_is_there) {
    CHECK(wrong([](World& w) { w.tracks = {}; }) == Why::tracks);
    CHECK(wrong([](World& w) { w.tracks.t_ns = w.now - 700 * kMs; }) == Why::tracks);
    CHECK(wrong([](World& w) { w.tracks.t_ns = w.now + 50 * kMs; }) == Why::tracks);
    CHECK(wrong([](World& w) { w.tracks.epoch = 1; }) == Why::tracks);
    CHECK(wrong([](World& w) { w.tracks.n = 1; w.tracks.t[0].x = NaN; }) == Why::tracks);
    CHECK(wrong([](World& w) { w.tracks.n = 1000; }) == Why::tracks);
}
TEST(the_way_to_stop_from_any_state) {
    std::mt19937 g(1);
    std::uniform_real_distribution<double> u(-1, 1);
    Planner p;
    for (int i = 0; i < 3000; ++i) {
        World w;
        w.size = 4;
        w.at(5 * u(g), 5 * u(g), 3 * u(g), 1.5 * u(g), 1.2 * u(g));
        w.look();
        if (i % 3) w.permit = {};
        if (i % 4 == 0) w.map = {};
        p.step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
        if (!stop_is_right(w.plan, w.pose.p, w.pose.v, w.pose.w)) { CHECK(false); std::printf("  v %g w %g n %u\n", double(w.pose.v), double(w.pose.w), w.plan.n_stop); return; }
    }
}
TEST(drives_to_the_goal) {
    Planner p; World w;
    w.at(0, 0, 0); w.to(12, 1);
    for (int i = 0; i < 200 && !(p.trace().why == Why::arrived && w.pose.v == 0); ++i) w.step(p);
    CHECK(p.trace().why == Why::arrived);
    CHECK_NEAR(std::hypot(w.pose.p.x - 12, w.pose.p.y - 1), 0, 0.3);
    CHECK(w.fastest > 1.4); CHECK(w.fastest < 1.52);
}
TEST(slow_and_creep_are_limits) {
    for (auto [c, most] : {std::pair{Command::slow, 0.5}, std::pair{Command::creep, 0.2}}) {
        Planner p; World w;
        w.at(0, 0, 0); w.to(6, 0); w.permit.command = c;
        for (int i = 0; i < 60; ++i) w.step(p);
        CHECK(w.fastest < most + 0.01); CHECK(w.fastest > most - 0.05);
    }
}
TEST(turns_like_a_car) {
    Planner p; World w;
    w.at(0, 0, 0); w.to(-5, 0.5);               // behind it
    double sharpest = 0;
    for (int i = 0; i < 250 && p.trace().why != Why::arrived; ++i) { w.step(p); if (w.pose.v > 0.1f) sharpest = std::max(sharpest, std::abs(double(w.pose.w / w.pose.v))); if (w.pose.v == 0) CHECK(w.pose.w == 0); }
    CHECK(p.trace().why == Why::arrived);
    CHECK(sharpest < 1 / num::turn_radius_min + 0.1);
}
TEST(comes_to_goals_all_around) {                // with base_link, and stays there
    for (int k = 0; k < 40; ++k) {
        Planner p; World w;
        const double a = 2.399 * k, r = 1.5 + 0.4 * (k % 23), x = r * std::cos(a), y = r * std::sin(a);
        w.at(0, 0, 0); w.to(x, y);
        int stood = 0;
        for (int i = 0; i < 400 && stood < 30; ++i) { w.step(p); stood = p.trace().why == Why::arrived && w.pose.v == 0 ? stood + 1 : 0; }
        CHECK(stood == 30);
        CHECK(std::hypot(w.pose.p.x - x, w.pose.p.y - y) < 0.32);
    }
}
// A step that took too long (who runs the planner says so): of its plan only the way to stop is left. Then it goes on as if nothing had been.
TEST(a_late_step_is_a_stop_and_no_more) {
    for (int row : {1, 5, 12}) {
        Planner p; World w;
        w.ground = [](double, double y) { return std::abs(y) > 2 ? wall() : Cell{}; };
        w.at(0, 0, 0); w.to(12, 0);
        for (int i = 0; i < 25; ++i) w.step(p);
        const double v = w.pose.v;
        CHECK(v > 1.0);
        for (int i = 0; i < row; ++i) {
            w.late = true; w.step(p);
            CHECK(w.plan.result == chair::PlanResult::late && w.plan.n_way == 0 && p.trace().why == Why::late);
            CHECK(w.plan.n_stop > 1 && w.plan.stop[w.plan.n_stop - 1].v == 0);
        }
        CHECK(w.pose.v < v);
        w.late = false; w.step(p);              // at once, and not only within a second
        CHECK(w.plan.result == chair::PlanResult::good && w.plan.n_way > 1);
        for (int i = 0; i < 200 && p.trace().why != Why::arrived; ++i) w.step(p);
        CHECK(p.trace().why == Why::arrived);
    }
}
TEST(late_steps_at_random) {                    // one in twenty: past somebody who stands there
    for (int k = 0; k < 6; ++k) {
        Planner p; World w; std::mt19937 g(unsigned(k) + 1);
        w.ground = [](double, double y) { return std::abs(y) > 1.5 ? wall() : Cell{}; };
        w.people.push_back({4, 0.03 * (k - 2), 0, 0, 5}); w.at(0, 0, 0); w.to(12, 0);
        for (int i = 0; i < 600 && p.trace().why != Why::arrived; ++i) { w.late = g() % 20 == 0; w.step(p); }
        CHECK(p.trace().why == Why::arrived);
        CHECK(w.least_person > num::person_stop);
    }
}
TEST(round_a_thing) {
    Planner p; World w;
    w.ground = [](double x, double y) { return std::abs(y) > 2.5 || (std::abs(x - 4) < 0.4 && std::abs(y) < 0.5) ? wall() : Cell{}; };
    w.at(0, 0, 0); w.to(8, 0);
    double least = 1;
    for (int i = 0; i < 200 && p.trace().why != Why::arrived; ++i) { w.step(p); least = std::min(least, w.room(thing)); }
    CHECK(p.trace().why == Why::arrived);
    CHECK(least > 0.05);
    for (int i = 0; i < 60; ++i) w.step(p);     // and there it stays
    CHECK(p.trace().why == Why::arrived && w.pose.v == 0);
    CHECK(std::hypot(w.pose.p.x - 8, w.pose.p.y) < 0.35);                           // within what the rules call there
}
TEST(keeps_off_the_road) {
    Planner p; World w;
    w.ground = [](double x, double y) { return y < -0.9 ? road() : y > 1.6 ? wall() : (std::hypot(x - 5, y - 0.9) < 0.3) ? wall() : Cell{}; };
    w.at(0, 0, 0); w.to(10, 0);
    double least = 1;
    for (int i = 0; i < 300 && p.trace().why != Why::arrived; ++i) { w.step(p); least = std::min(least, w.room(edge)); }
    CHECK(p.trace().why == Why::arrived);
    CHECK(least > num::road_stop - 0.03);
    std::printf("  least to the road %.2f m\n", least);
}
TEST(stands_before_unseen_ground) {
    Planner p; World w;
    w.ground = [](double x, double) { return x > 5 ? unseen() : Cell{}; };
    w.at(0, 0, 0); w.to(9, 0);
    for (int i = 0; i < 150; ++i) w.step(p);
    CHECK(w.pose.p.x + num::hull_front < 5.0 - num::road_stop + 0.03);
    CHECK(w.pose.p.x + num::hull_front > 4.0);
    CHECK(w.pose.v == 0);
}
TEST(a_road_across_is_not_crossed) {
    Planner p; World w;
    w.ground = [](double x, double) { return x > 5 && x < 9 ? road() : Cell{}; };
    w.at(0, 0, 0); w.to(11, 0);
    for (int i = 0; i < 200; ++i) { w.step(p); if (w.room(edge) < num::road_stop - 0.04) { CHECK(false); break; } }
}
TEST(a_person_without_a_track_is_a_thing) {
    Planner p; World w;
    w.ground = [](double x, double y) { return std::abs(y) > 0.9 ? wall() : std::hypot(x - 4, y) < 0.25 ? Cell{Cls::person, Use::unknown, 1} : Cell{}; };
    w.at(0, 0, 0); w.to(8, 0);
    for (int i = 0; i < 100; ++i) w.step(p);
    CHECK(w.pose.p.x + num::hull_front < 3.8);
}
TEST(meets_people) {
    struct { double width, y, vx, vy, x; } cases[] = {{4, 0.0, -1.2, 0, 9}, {4, 0.3, -1.2, 0, 9}, {6, -4, 0, 1.2, 5}, {3, 0.1, 0, 0, 4}, {4, 0.0, 0.6, 0, 2.5}};
    for (const auto& c : cases) {
        Planner p; World w;
        w.ground = [&](double, double y) { return std::abs(y) > c.width / 2 && c.width < 5 ? wall() : Cell{}; };
        w.people.push_back({c.x, c.y, c.vx, c.vy, 5});
        w.at(0, 0, 0); w.to(12, 0);
        int i = 0;
        for (; i < 400 && p.trace().why != Why::arrived; ++i) w.step(p);
        std::printf("  person at (%g, %g) going (%g, %g): %.1f s, least %.2f m while it drives\n", c.x, c.y, c.vx, c.vy, 0.1 * i, w.least_person);
        CHECK(p.trace().why == Why::arrived);
        CHECK(w.least_person > num::person_stop);
    }
}
TEST(goes_round_on_the_side_asked) {
    for (auto side : {chair::Side::left, chair::Side::right}) {
        Planner p; World w;
        w.people.push_back({4, 0, 0, 0, 5});
        w.at(0, 0, 0); w.to(8, 0); w.permit.command = Command::detour; w.permit.side = side;
        double y = 0;
        for (int i = 0; i < 200 && p.trace().why != Why::arrived; ++i) { w.step(p); if (std::abs(w.pose.p.x - 3.6) < 0.3) y = w.pose.p.y; }
        CHECK(p.trace().why == Why::arrived);
        CHECK(side == chair::Side::left ? y > 0.4 : y < -0.4);
    }
}
TEST(backs_up) {
    Planner p; World w;
    w.at(0, 0, 0); w.permit.command = Command::back_up; w.permit.has_goal = false;
    for (int i = 0; i < 60; ++i) w.step(p);
    CHECK_NEAR(w.pose.p.x, -0.8, 0.08); CHECK(w.fastest < num::speed_back + 0.01);
    Planner q; World v;                         // somebody close behind: not at them
    v.at(0, 0, 0); v.permit.command = Command::back_up; v.people.push_back({-0.8, 0, 0, 0, 3});
    for (int i = 0; i < 60; ++i) v.step(q);
    CHECK(v.pose.p.x - num::hull_rear > -0.55 + num::person_stop - 0.02);
    Planner r; World u;                         // it rolls ahead: first it stops
    u.at(0, 0, 0, 0.8); u.permit.command = Command::back_up;
    u.look(); r.step(u.now, u.pose, u.map, u.tracks, u.permit, u.plan);
    CHECK(only_stops(u));
}
TEST(yields) {
    Planner p; World w;
    w.ground = [](double, double y) { return std::abs(y) > 0.7 ? wall() : Cell{}; };
    w.people.push_back({3, 0, 0, 0, 5});
    w.at(0, 0, 0); w.to(6, 0); w.permit.command = Command::yield;
    for (int i = 0; i < 100; ++i) w.step(p);
    CHECK(w.least_person > num::person_stop); CHECK(w.fastest < 0.52); CHECK(w.goods > 3);
}
TEST(follows) {
    Planner p; World w;
    w.people.push_back({3, 0, 0.9, 0, 5});
    w.at(0, 0, 0); w.permit.command = Command::follow; w.permit.target = 5; w.permit.has_goal = false;
    for (int i = 0; i < 150; ++i) w.step(p);
    const double behind = w.people[0].x - w.pose.p.x - num::hull_front;
    std::printf("  behind them %.2f m at %.2f m/s\n", behind, double(w.pose.v));
    CHECK(behind > 0.5 && behind < 2.5); CHECK_NEAR(w.pose.v, 0.9, 0.15);
    w.permit.target = 9;                        // nobody of that number, and no goal
    w.step(p);
    CHECK(w.plan.result == PlanResult::stop);
}
TEST(allocates_nothing) {
    Planner p; World w;
    w.ground = [](double x, double y) { return std::abs(y) > 2 || std::hypot(x - 4, y - 1) < 0.3 ? wall() : Cell{}; };
    w.people = {{6, 0, -1, 0, 1}, {3, 1, 0, -0.5, 2}, {8, -1, -1.2, 0.1, 3}};
    w.at(0, 0, 0); w.to(10, 0);
    for (int i = 0; i < 100; ++i) {
        w.look();
        const long before = taken;
        p.step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
        CHECK_EQ(long(taken), before);
        w.drive(p);
    }
}
CHECK_MAIN()
