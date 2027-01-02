// The planner in drawn worlds. Each thing that is missing, old, unknown or nonsense has a test: it never gives a way.
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <deque>
#include <limits>
#include <new>
#include <random>

#include "guard/chair_guard.hh"
#include "planner/motion.hh"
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
// The views get old in the middle of the curve, or are so from the start, and the guard cuts every command to slow while the permission still says 1.5 m/s. The chair
// runs behind its commands. It gets there all the same, by the plans' own bends, and no plan is for more than is let through once the chair has slowed down to it.
TEST(the_guard_lets_less_through_than_is_allowed) {
    for (const double from : {0.0, 2.5}) for (const double until : {99.0, 6.0}) for (auto [gx, gy] : {std::pair{8.0, 5.0}, std::pair{4.0, 3.0}}) {
        Planner p; guard::ChairGuard g; World w; chair::Plan plan, next;
        std::deque<std::pair<double, double>> sent(7, {0.0, 0.0});
        double x = 0, y = 0, h = 0, v = 0, turn = 0, over = 0, slow_for = 0, t = 0;
        const uint64_t t0 = w.now; float lets = 1.5f; bool there = false;
        w.to(gx, gy);
        for (int k = 0; k < 1500 && !there; ++k, t = k * 0.02) {
            w.now = t0 + uint64_t(k) * 20 * kMs; w.at(x, y, h, v, turn);
            slow_for = lets < 1 ? slow_for + 0.02 : 0;
            if (k % 5 == 0) {
                w.look(); p.guard_lets(lets); p.step(w.now, w.pose, w.map, w.tracks, w.permit, next);
                if (slow_for > 2.0) for (uint32_t i = 0; i < next.n_way; ++i) over = std::max(over, double(next.way[i].v) - lets);
            }
            if (k % 5 == 2) plan = next;
            guard::Seen s; s.pose = w.pose; s.pose.t_ns = w.now; s.map = w.map; s.tracks = w.tracks; s.plan = plan; s.permit = w.permit; s.views.n = 4;
            constexpr float yaw[4] = {0.44f, -0.44f, 2.44f, -2.44f};
            const uint64_t old = (t >= from && t < until ? 220 : 120) * kMs;
            for (uint32_t i = 0; i < 4; ++i) s.views.v[i] = {i, yaw[i], 0.87f, w.now - old, true};
            const guard::Out o = g.step(w.now, s, false);
            lets = o.cap.v;
            sent.push_back({o.v, o.w}); sent.pop_front();
            v += (sent.front().first - v) * 0.02 / 0.12; turn += (sent.front().second - turn) * 0.02 / 0.12;
            x += v * 0.02 * std::cos(h); y += v * 0.02 * std::sin(h); h = wrap(h + turn * 0.02);
            there = p.trace().why == Why::arrived && std::abs(v) < 0.01;
        }
        CHECK(there); CHECK(t < 22); CHECK(std::hypot(x - gx, y - gy) < 0.32); CHECK(over < 0.02);
    }
}
TEST(a_word_of_the_guard_is_only_ever_slower) {
    const auto fastest = [](float lets, float may) {
        Planner p; World w; w.at(0, 0, 0); w.to(12, 0); w.permit.v_max = may; p.guard_lets(lets);
        for (int i = 0; i < 40; ++i) w.step(p);
        return w.fastest;
    };
    CHECK(fastest(1.5f, 0.3f) < 0.31); CHECK(fastest(9.0f, 1.5f) < num::speed_max + 0.02); CHECK(fastest(0.3f, 1.5f) < 0.31);
    for (const float none : {0.0f, -1.0f, NaN}) CHECK(fastest(none, 1.5f) < num::speed_slow + 0.01);      // it stands now: how fast after that, nobody has said
    CHECK(fastest(0.0f, 0.2f) < 0.21);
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
// What the speed alone could do: the chair goes straight on, and after a moment changes to some speed between standing and what it has. m, the best of them.
static double by_speed(const World& w, double v0, const world::Person& o) {
    double best = -9;
    for (int part = 0; part <= 10; ++part) for (double wait = 0; wait < 1.1; wait += 0.2) {
        double x = w.pose.p.x, v = w.pose.v, least = 9, ahead;
        for (double t = 0.05; t < 5; t += 0.05) {
            const double to = t < wait ? double(w.pose.v) : v0 * part / 10;
            v = to > v ? std::min(to, v + 0.03) : std::max(to, v - 0.05); x += 0.05 * v;
            least = std::min(least, planner::gap({x, w.pose.p.y, 0}, o.x + o.vx * t, o.y + o.vy * t, 0.25, ahead));
        }
        best = std::max(best, least);
    }
    return best;
}
TEST(lets_cross_who_gives_no_way) {             // from aside and behind-aside, in view all the time; they would meet in 2 to 3 s
    int moving = 0, standing = 0, hopeless = 0, there = 0, extra = 0; double fastest_over = 0;
    for (int k = 0; k < 50; ++k) {
        std::mt19937 g(unsigned(k) + 1);
        const auto u = [&](double a, double b) { return std::uniform_real_distribution<>(a, b)(g); };
        Planner p; World w;
        w.ground = [](double, double y) { return std::abs(y) > 5 ? wall() : Cell{}; };
        const double v0 = u(0.5, 1.2);
        w.at(0, 0, 0); w.to(10, 0); w.permit.v_max = float(v0);
        for (int i = 0; i < 25; ++i) w.step(p);
        const double in = u(2, 3), fast = u(0.7, 1.0), side = g() % 2 ? 1 : -1, dir = u(40, 110) / 57.3, vx = fast * std::cos(dir), vy = -side * fast * std::sin(dir);
        w.people.push_back({w.pose.p.x + w.pose.v * in + u(-0.16, 0.85) - vx * in, w.pose.p.y - vy * in, vx, vy, 9});
        const double could = by_speed(w, v0, w.people[0]);
        bool moved = false, stood = false; double ahead, least = 9;
        w.fastest = 0;
        for (int i = 0; i < 400 && p.trace().why != Why::arrived; ++i) {
            w.step(p);
            const double d = planner::gap(w.pose.p, w.people[0].x, w.people[0].y, 0.25, ahead);
            least = std::min(least, d);
            if (d < 0) (std::abs(w.pose.v) > 0.03 ? moved : stood) = true;
        }
        moving += moved; standing += stood && !moved; hopeless += could < 0; extra += (moved || stood) && could > 0.05; there += p.trace().why == Why::arrived;
        fastest_over = std::max(fastest_over, w.fastest - v0);
    }
    std::printf("  50 crossings: touched by the moving chair %d, standing %d, where no speed avoids it %d; %d there\n", moving, standing, hopeless, there);
    CHECK(moving == 0); CHECK(extra == 0); CHECK(standing <= hopeless + 1); CHECK(there == 50); CHECK(fastest_over < 0.01);
}
// Somebody stands in the way and there is no room beside them: back a little over the ground it came by, to try from there. Not at somebody who came to stand
// behind it meanwhile, and not over ground that it does not see now. When who stood before it is gone, it goes on, whatever is behind.
TEST(back_from_who_stands) {
    for (int c = 0; c < 3; ++c) {
        Planner p; World w; bool blind = false;
        w.ground = [&](double x, double y) { Cell q = std::abs(y) > 0.9 ? wall() : Cell{}; if (blind && x < w.pose.p.x - num::hull_rear - 0.05) q.age = 250; return q; };
        w.people.push_back({5, 0.01, 0, 0, 5});
        w.at(0, 0, 0); w.to(8, 0);
        double most = 0, back = 0; bool stood = false;
        for (int i = 0; i < 900 && p.trace().why != Why::arrived; ++i) {
            if (i == 500) w.people[0].x = 50;
            w.step(p);
            if (!stood) most = std::max(most, w.pose.p.x);               // from there on: from where it stood when they came behind it
            if (i < 500) back = std::max(back, most - w.pose.p.x);
            if (c && !stood && w.pose.p.x > 1.5 && std::abs(w.pose.v) < 0.03) { stood = true; most = w.pose.p.x; back = 0; if (c == 1) w.people.push_back({w.pose.p.x - num::hull_rear - 0.6, 0, 0, 0, 6}); else blind = true; }
        }
        std::printf("  %s: back %.2f m, %s, least %.2f m to a person\n", c == 0 ? "nobody behind" : c == 1 ? "somebody behind" : "not seen behind", back, p.trace().why == Why::arrived ? "there" : "not there", w.least_person);
        CHECK(w.least_person > num::person_stop); CHECK(p.trace().why == Why::arrived); CHECK(c == 0 || stood);
        CHECK(c == 0 ? back > 1.0 : c == 1 ? back < 0.35 - num::person_stop : back < 0.05);
    }
}
// Something comes into the driving box, and the map's cells make its distance jump by some centimetres, or not change at all while the chair comes nearer. It
// turns away from it or stands; it does not slide along it, a little nearer with every step. Two poles each time; the first worlds are ones in which it did.
TEST(does_not_slide_along_a_thing) {
    double least = 9; int there = 0, n = 0, close = 0;
    const unsigned did[] = {592, 189, 387, 559, 85};
    for (unsigned k = 0; n < 60; ++k) {
        std::mt19937 g((k < 5 ? did[k] : k) + 1);
        const auto u = [&](double a, double b) { return std::uniform_real_distribution<>(a, b)(g); };
        Planner p; World w;
        const double r = u(.06, .2), x = u(.6, 2.2), y = u(-.9, .9), X = u(1.5, 3.5), Y = u(-1.5, 1.5), R = u(.1, .35);
        if (std::abs(y) - r < .5 && x < 1.2) continue;
        w.ground = [=](double a, double b) { return std::abs(b) > 2 || std::hypot(a - x, b - y) < r || std::hypot(a - X, b - Y) < R ? wall() : Cell{}; };
        const double v = u(0, .8); w.at(0, 0, u(-.4, .4), v, v * u(-1, 1)); w.to(6, u(-1.2, 1.2));
        // the outline against the poles themselves, not their cells
        const auto gap = [&] { double ahead; return std::min(planner::gap(w.pose.p, x, y, r, ahead), planner::gap(w.pose.p, X, Y, R, ahead)); };
        if (gap() < 0.15 + v * num::brake_delay + v * v / (2 * num::decel_sure)) continue;               // from there it could not even stop
        double nearest = 9;
        for (int i = 0; i < 400 && p.trace().why != Why::arrived; ++i) { w.step(p); nearest = std::min(nearest, gap()); }
        ++n; least = std::min(least, nearest); close += nearest < 0.15; there += p.trace().why == Why::arrived;
        CHECK(nearest > 0.03);
    }
    std::printf("  %d of %d there, in %d of them nearer than 0.15 m for a while, never nearer than %.3f m\n", there, n, close, least);
    CHECK(close > 5);
}
// Settings::comes, off unless asked for: slower in time beside somebody who comes up from the side by himself, and down to what the rules allow for a person with
// decel_sure, not as for a wish.
TEST(slower_in_time_beside_who_comes_by_himself) {
    double faster[2] = {0, 0}, later[2] = {0, 0};
    for (int on = 0; on < 2; ++on) {
        planner::Settings set; set.comes = on;
        const double who[][5] = {{0.46, 1.24, 1.24, -1.21, -0.95}, {1.16, 1.98, 1.55, -1.20, -1.06}, {0.48, 0.73, 1.01, -0.89, -0.67}, {0.42, 1.82, -1.68, -1.04, 0.90}};      // the chair's speed; where they are, and how they walk
        for (const auto& o : who) {
            Planner p(set); World w; w.at(0, 0, 0, o[0]); w.to(7, 0); w.people = {{o[1], o[2], o[3], o[4], 4}};
            w.look(); p.step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
            CHECK(stop_is_right(w.plan, w.pose.p, w.pose.v, w.pose.w));
            for (uint32_t i = 0; i < w.plan.n_way; ++i) {
                const auto& q = w.plan.way[i]; double ahead;
                const double far = planner::gap({q.x, q.y, q.heading}, o[1] + o[3] * q.t, o[2] + o[4] * q.t, 0.25, ahead), may = far < num::person_creep ? num::speed_creep : far < num::person_slow ? num::speed_slow : 9.0;
                faster[on] = std::max(faster[on], q.v - std::max(may, o[0] - num::decel_sure * q.t));
            }
        }
        Planner p(set); World w; w.at(0, 0, 0, 1.2); w.to(7, 0); w.permit.v_max = 0.5f; w.permit.reason = chair::Reason::person;
        w.look(); p.step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
        CHECK(w.plan.n_way > 5); later[on] = w.plan.way[5].v;
    }
    std::printf("  too fast by %.2f m/s, with it %.2f; 0.5 s after the word %.2f m/s, with it %.2f\n", faster[0], faster[1], later[0], later[1]);
    CHECK(faster[0] > 0.5); CHECK(faster[1] < 0.05); CHECK(later[1] < 0.75 && later[0] > 0.8);
}
// Stopped beside a thing that leaves 1.2 m to the kerb, it gets out by its second manoeuvre from there, and that goes on for metres at creep speed: it leaves it
// when the plain way leads on again, and not for a single step.
TEST(leaves_a_manoeuvre_when_the_way_is_free_again) {
    double longest = 0;
    for (const auto& q : {chair::Pose2{9.0077, -0.3151, 0.2288}, {8.9992, -0.2894, 0.1764}, {8.9407, -0.3531, 0.1932}, {8.9755, -0.3317, 0.1690}, {8.9074, -0.3214, 0.1036}}) {
        Planner p; World w; w.at(q.x, q.y, q.heading); w.to(20, 0);
        w.ground = [](double x, double y) { return x >= 8 && x < 9 && y >= 0.1 ? wall() : y < -1.2 ? road() : y < -1.1 ? Cell{chair::Cls::kerb} : y >= 1.1 ? wall() : Cell{}; };
        int i = 0, times = 0; bool was = false;
        for (; i < 300 && w.pose.p.x < 13; ++i) { w.step(p); const bool is = p.trace().manoeuvres; times += is && !was; was = is; }
        longest = std::max(longest, 0.1 * i);
        CHECK(w.pose.p.x >= 13); CHECK(times <= 3);
    }
    std::printf("  4 m on after %.1f s at most\n", longest);
    CHECK(longest < 13);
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
// To make room it goes back as one leg of some length, or not at all: not for a moment's word, not at people who wait behind, not over what it does not see.
TEST(yields_back_or_stands) {
    const char* const names[] = {"free behind", "asked for a moment", "somebody waits behind", "not seen behind", "a wall behind"};
    for (int c = 0; c < 5; ++c) {
        Planner p; World w;
        w.ground = [&](double x, double y) {
            Cell q = std::abs(y) > 0.7 || (c == 4 && x < -num::box_rear - 0.25) ? wall() : Cell{};
            if (c == 3 && x < w.pose.p.x - num::hull_rear - 0.05) q.age = 250;
            return q;
        };
        w.people.push_back({num::hull_front + 0.4, 0, 0, 0, 5});
        if (c == 2) w.people.push_back({-num::hull_rear - 0.8, 0.1, 0, 0, 6});
        w.at(0, 0, 0); w.to(6, 0);
        double least = 0, most = 0; int legs = 0; bool back = false;
        for (int i = 0; i < 80; ++i) {
            w.permit.command = c == 1 && i % 8 > 4 ? Command::slow : Command::yield; w.permit.v_max = 0.5f;
            w.step(p);
            if (w.pose.v < -0.005 && !back) ++legs;
            back = w.pose.v < -0.005;
            least = std::min(least, w.pose.p.x); most = std::max(most, w.pose.p.x);
        }
        std::printf("  %s: back %.2f m in %d legs\n", names[c], -least, legs);
        CHECK(w.least_person > num::person_stop);
        if (c == 0) { CHECK(-least > 0.3 && -least < 0.45); CHECK(legs == 1); } else { CHECK(least > -0.001); CHECK(legs == 0); }
    }
}
// Ahead from where it stands: whatever is asked, the way never goes back a little first.
TEST(ahead_is_never_back) {
    for (Command c : {Command::go, Command::slow, Command::creep, Command::detour}) {
        Planner p; World w;
        w.people.push_back({1.6, 0.3, 0, 0, 5});
        w.at(0, 0, 0.1); w.to(6, 0); w.permit.command = c;
        for (int i = 0; i < 40; ++i) {
            if (i == 6) w.people[0].x = 9;
            w.step(p);
            for (uint32_t k = 0; k < w.plan.n_way; ++k) CHECK(w.plan.way[k].v >= 0);
        }
    }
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
