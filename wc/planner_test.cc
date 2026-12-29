// planner_test: WcPlanner alone, its inputs by hand and a stand-in for the chair that does what it is told (a first-order
// lag). The closed loop with the simulated chair is chariot-workbench's.
#include <cstdlib>
#include <functional>
#include <limits>

#include "test/check.hh"
#include "wc/planner.hh"

using namespace wc;
using S = WcPlanner::State;

#define CHECK_STR(a, b) do { const std::string va_ = (a), vb_ = (b); if (va_ != vb_) { ++check::failures(); \
    std::printf("  FAIL %s:%d: '%s', not '%s'\n", __FILE__, __LINE__, va_.c_str(), vb_.c_str()); } } while (0)

namespace {
const SafetyLimits& limits() {
    static const SafetyLimits l = [] {
        SafetyLimits x; std::string why; const char* f = std::getenv("SAFETY_LIMITS");
        if (!load_safety_limits(f ? f : "", &x, &why)) { std::printf("no limits: %s\n", why.c_str()); std::exit(2); }
        return x;
    }();
    return l;
}
TrajGenParams path(double length = 20, const char* profile = "straight") {
    TrajGenParams t; t.profile = profile; t.s_stop = length; return t;
}

struct Rig {
    WcPlanner pl;
    uint64_t now = 100000;
    nc::Pose at; double v = 0;
    double wall = std::numeric_limits<double>::infinity();   // x of a wall's near face; inf: none
    bool ego = true, grid = true, mode_feed = true;
    Mode mode = Mode::MANUAL;
    nc::Trajectory last; bool published = false; int n = 0; double v_cmd = 0;
    std::function<void(Rig&)> each;
    explicit Rig(PlannerParams p = {}) : pl(p, limits()) {}
    double front() const { return at.x + limits().front; }
    void step() {                                       // 50 ms
        now += 50;
        if (each) each(*this);
        if (ego) pl.on_ego(at, v, now * 1e-3, now);
        if (grid && now % 100 == 0) {
            std::vector<trajplan::GridCell> c;
            if (std::isfinite(wall)) for (double y = -0.5; y <= 0.5; y += 0.1) c.push_back({wall + 0.05, y});
            pl.on_grid(c, now);
        }
        if (mode_feed && now % 500 == 0) pl.on_mode(mode, now);
        published = pl.tick(now, &last);
        if (published) { ++n; v_cmd = last.points.front().velocity > last.points[2].velocity ? last.points.front().velocity : last.points[2].velocity; }
        else v_cmd = 0;
        v += (v_cmd - v) * 0.2; if (v < 0.001) v = 0;
        at.x += v * 0.05;
    }
    void run(uint64_t ms) { for (uint64_t e = now + ms; now < e;) step(); }
    void set_mode(Mode m) { mode = m; pl.on_mode(m, now); }
    void drive(TrajGenParams t = path()) {
        run(600); CHECK_STR(pl.start(t, now), ""); run(300);
        CHECK(pl.state() == S::READY); set_mode(Mode::AUTO); step();
    }
    bool stood() const { return v < 0.05; }
};
}  // namespace

TEST(nothing_is_published_without_a_start) {
    Rig r; r.set_mode(Mode::AUTO); r.run(3000);
    CHECK_EQ(r.n, 0); CHECK(r.pl.state() == S::IDLE);
}

TEST(a_start_stands_until_auto_and_then_drives) {
    Rig r; r.run(600); CHECK(r.pl.start(path(), r.now).empty());
    r.run(2000);
    CHECK(r.pl.state() == S::READY); CHECK(r.n > 30); CHECK_EQ(r.at.x, 0.0);
    for (auto& p : r.last.points) CHECK(p.velocity == 0);
    r.set_mode(Mode::AUTO); r.run(4000);
    CHECK(r.pl.state() == S::DRIVING); CHECK(r.v > 0.7);
}

TEST(a_start_is_refused_with_its_reason) {
    { WcPlanner p({}, SafetyLimits{}); CHECK_STR(p.start(path(), 1000), "no safety limits"); }
    { PlannerParams q; q.stop.decel = 0; Rig r(q); r.run(600); CHECK_STR(r.pl.start(path(), r.now), "no stop model"); }
    { Rig r; r.ego = false; r.run(600); CHECK_STR(r.pl.start(path(), r.now), "pose lost"); }
    { Rig r; r.grid = false; r.run(600); CHECK_STR(r.pl.start(path(), r.now), "obstacle grid lost"); }
    { Rig r; r.mode_feed = false; r.run(600); CHECK_STR(r.pl.start(path(), r.now), "arbiter lost"); }
    { Rig r; r.run(600); r.set_mode(Mode::OVERRIDE); CHECK(!r.pl.start(path(), r.now).empty()); }
    { Rig r; r.run(600); r.set_mode(Mode::ESTOP); CHECK(!r.pl.start(path(), r.now).empty()); }
    { Rig r; r.run(600); r.pl.on_ego(r.at, 0.3, 1, r.now); CHECK_STR(r.pl.start(path(), r.now), "the chair is moving"); }
    { Rig r; r.drive(); r.run(1000); CHECK_STR(r.pl.start(path(), r.now), "driving: stop first"); }
    { Rig r; r.run(600); CHECK(!r.pl.start(path(20, "sideways"), r.now).empty()); CHECK(!r.pl.start(path(-1), r.now).empty()); }
}

TEST(a_start_expires_and_does_not_outlive_a_moved_chair) {
    { Rig r; r.run(600); r.pl.start(path(), r.now); r.run(PlannerParams{}.start_valid_ms + 200);
      CHECK(r.pl.state() == S::ENDED); r.set_mode(Mode::AUTO); int n = r.n; r.run(2000); CHECK_EQ(r.n, n); CHECK_EQ(r.at.x, 0.0); }
    { Rig r; r.run(600); r.pl.start(path(), r.now); r.run(200); r.at.x = 0.5; r.run(200);
      CHECK(r.pl.state() == S::ENDED); r.set_mode(Mode::AUTO); r.run(2000); CHECK_EQ(r.at.x, 0.5); }
}

TEST(it_stands_before_a_wall_and_goes_on_when_it_leaves_in_time) {
    Rig q; q.wall = 5; q.drive();
    while (q.pl.state() != S::WAITING && q.now < 200000) q.step();
    CHECK(q.stood()); CHECK(q.front() < 5.0 - 0.5); CHECK(q.front() > 5.0 - 1.2);
    q.run(2000); CHECK(q.pl.state() == S::WAITING);
    const double x = q.at.x;
    q.wall = std::numeric_limits<double>::infinity();
    q.run(900); CHECK(q.at.x < x + 0.01);                    // not at once: clear for 1 s first
    q.run(3000); CHECK(q.pl.state() == S::DRIVING); CHECK(q.at.x > x + 0.3);
}

// The wait ends at 5.000 s of standing. The wall leaves so that the way has been clear for clear_ms just before or just
// after that.
TEST(the_edge_at_the_controllers_wait) {
    for (int early : {1, 0}) {
        Rig r; r.wall = 3; r.drive();
        while (r.pl.state() != S::WAITING && r.now < 200000) r.step();
        const uint64_t leaves = kControllerWaitMs - PlannerParams{}.clear_ms - (early ? 400 : 0);
        while (r.pl.standing_ms(r.now) < leaves) r.step();
        CHECK(r.pl.state() == S::WAITING);
        r.wall = std::numeric_limits<double>::infinity();
        const double x = r.at.x;
        r.run(3000);
        if (early) { CHECK(r.pl.state() == S::DRIVING); CHECK(r.at.x > x + 0.2); }
        else       { CHECK(r.pl.state() == S::ENDED); CHECK_STR(r.pl.reason(), "the way stayed blocked"); CHECK(r.at.x < x + 0.01); }
    }
    // to the millisecond, without the rig's 50 ms
    WcPlanner p({}, limits()); nc::Trajectory t; uint64_t t0 = 100000;
    auto feed = [&](uint64_t now) { p.on_ego({}, 0, now * 1e-3, now); p.on_grid({{limits().front + 0.2, 0}}, now); p.on_mode(Mode::AUTO, now); };
    feed(t0); CHECK(p.start(path(), t0).empty()); CHECK(p.tick(t0, &t));          // stands from t0 on
    feed(t0 + kControllerWaitMs - 1); CHECK(p.tick(t0 + kControllerWaitMs - 1, &t)); CHECK(p.state() == S::WAITING);
    feed(t0 + kControllerWaitMs); p.tick(t0 + kControllerWaitMs, &t); CHECK(p.state() == S::ENDED);
}

TEST(a_flickering_obstacle_does_not_let_it_creep) {
    // seen and not seen in turn, with gaps shorter than clear_ms: it stands as before a solid one, and then it is over
    for (uint64_t gap : {200, 500, 900}) {
        Rig solid; solid.wall = 5; solid.drive(); solid.run(20000);
        Rig r; r.drive();
        r.each = [gap](Rig& q) { q.wall = q.now % (gap + 200) < gap ? std::numeric_limits<double>::infinity() : 5.0; };
        r.run(20000);
        CHECK(r.pl.state() == S::ENDED); CHECK_STR(r.pl.reason(), "the way stayed blocked");
        CHECK(r.front() < 5.0 - 0.5); CHECK_NEAR(r.at.x, solid.at.x, 0.15);
    }
}

TEST(every_end_latches_until_a_new_start) {
    struct Case { const char* name; std::function<void(Rig&)> breaks, heals; const char* reason; };
    const double inf = std::numeric_limits<double>::infinity();
    const std::vector<Case> cases = {
        {"stop", [](Rig& r) { r.pl.stop(r.now); }, [](Rig&) {}, "asked to stop"},
        {"pose", [](Rig& r) { r.ego = false; }, [](Rig& r) { r.ego = true; }, "pose lost"},
        {"grid", [](Rig& r) { r.grid = false; }, [](Rig& r) { r.grid = true; }, "obstacle grid lost"},
        {"arbiter", [](Rig& r) { r.mode_feed = false; }, [](Rig& r) { r.mode_feed = true; }, "arbiter lost"},
        {"takeover", [](Rig& r) { r.set_mode(Mode::OVERRIDE); }, [](Rig& r) { r.set_mode(Mode::AUTO); }, "the drive was taken: OVERRIDE"},
        {"e-stop", [](Rig& r) { r.set_mode(Mode::ESTOP); }, [](Rig& r) { r.set_mode(Mode::AUTO); }, "the drive was taken: ESTOP"},
        {"hand-over", [](Rig& r) { r.set_mode(Mode::MANUAL); }, [](Rig& r) { r.set_mode(Mode::AUTO); }, "the drive was taken: MANUAL"},
        {"a takeover shorter than a tick", [](Rig& r) { r.set_mode(Mode::OVERRIDE); r.set_mode(Mode::AUTO); }, [](Rig&) {}, "the drive was taken: OVERRIDE"},
        {"pushed aside", [](Rig& r) { r.at.y = 1.0; }, [](Rig& r) { r.at.y = 0; }, "off the path"},
        {"blocked", [](Rig& r) { r.wall = r.front() + 1.5; r.run(9000); }, [inf](Rig& r) { r.wall = inf; }, "the way stayed blocked"},
    };
    for (const auto& c : cases) {
        Rig r; r.drive(); r.run(3000); CHECK(r.v > 0.6);
        c.breaks(r);
        // the end comes within the longest age limit, and from then on no trajectory has a speed
        for (int i = 0; i < 40 && r.pl.state() != S::ENDED; ++i) r.step();
        CHECK(r.pl.state() == S::ENDED);
        if (r.pl.reason() != c.reason) { ++check::failures(); std::printf("  FAIL %s: reason '%s'\n", c.name, r.pl.reason().c_str()); }
        for (int i = 0; i < 80; ++i) { r.step(); if (r.published) for (auto& p : r.last.points) CHECK(p.velocity == 0); }
        CHECK(r.stood()); const double x = r.at.x; const int n = r.n;
        c.heals(r); r.set_mode(Mode::AUTO); r.run(20000);
        if (r.n != n || r.at.x != x) { ++check::failures(); std::printf("  FAIL %s: it went on by itself\n", c.name); }
        r.at.y = 0; r.set_mode(Mode::MANUAL); r.run(600);
        CHECK(r.pl.start(path(), r.now).empty()); r.set_mode(Mode::AUTO); r.run(3000);
        CHECK(r.pl.state() == S::DRIVING); CHECK(r.at.x > x + 0.5);
    }
}

TEST(the_end_of_the_path_is_the_end_of_the_drive) {
    Rig r; r.drive(path(3)); r.run(15000);
    CHECK(r.pl.state() == S::ENDED); CHECK_STR(r.pl.reason(), "arrived"); CHECK_NEAR(r.at.x, 3.0, 0.15);
    const int n = r.n; r.run(5000); CHECK_EQ(r.n, n);
}

TEST(old_and_impossible_inputs_do_not_count) {
    WcPlanner p({}, limits());
    p.on_mode(Mode::MANUAL, 10000); p.on_grid({}, 10000);
    p.on_ego({}, 0, 1, 9000); CHECK_STR(p.start(path(), 10000), "pose lost");       // measured 1 s ago
    p.on_ego({}, 0, 1, 20000); CHECK_STR(p.start(path(), 10000), "pose lost");      // measured in the future
    WcPlanner q({}, limits()); q.on_mode(Mode::MANUAL, 10000); q.on_grid({}, 10000);
    q.on_ego({std::nan(""), 0, 0}, 0, 1, 10000); CHECK_STR(q.start(path(), 10000), "pose lost");
    uint64_t m = 0;
    CHECK(measured_ms(5000000000ull, 5200000000ull, 7000, &m)); CHECK_EQ(m, uint64_t(6800));
    CHECK(measured_ms(5030000000ull, 5000000000ull, 7000, &m)); CHECK(!measured_ms(5100000000ull, 5000000000ull, 7000, &m));
}

CHECK_MAIN()
