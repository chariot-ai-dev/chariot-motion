#include <cstdlib>
#include <fstream>
#include <functional>
#include <set>

#include "fault/drive_level.hh"
#include "test/check.hh"

using namespace fault;

namespace {
std::string env(const char* n) { const char* v = std::getenv(n); return v ? v : ""; }
Table table() {
    Table t; std::string why;
    if (!load_table(env("FAULT_TABLE"), &t, &why)) { std::printf("%s\n", why.c_str()); std::exit(2); }
    return t;
}
std::vector<Camera> rig() {
    std::vector<Camera> r; std::string why;
    if (!load_rig(env("CAMERA_RIG"), &r, &why)) { std::printf("%s\n", why.c_str()); std::exit(2); }
    return r;
}
// Everything healthy every 20 ms, except what is in `off`.
struct Rig {
    DriveLevel d{table(), rig()};
    uint64_t now = 100000, refused = 0; std::set<std::string> off; bool up = true;
    Level l = Level::STOP;
    void step() {
        now += 20;
        for (const char* c : {"fl", "fr", "rl", "rr"}) if (!off.count(c)) d.on_camera(c, true, now);
        if (!off.count("map")) d.on_map(now);
        d.on_map_refused(refused);
        if (!off.count("odometry")) d.on_odometry(now);
        if (!off.count("arbiter")) d.on_arbiter(now);
        if (!off.count("link")) d.on_link(up, now);
        l = d.evaluate(now);
    }
    void run(uint64_t t) { for (uint64_t e = now + t; now < e;) step(); }
    bool has(const char* s) const { return d.reason().find(s) != std::string::npos; }
};
}  // namespace

TEST(all_well_is_normal_and_nothing_seen_yet_is_stop) {
    DriveLevel d(table(), rig()); CHECK(d.evaluate(1000) == Level::STOP);
    Rig r; r.run(100); CHECK(r.l == Level::NORMAL); CHECK(r.d.reason().empty());
}

TEST(each_input_lost_and_restored) {
    const Table t = table();
    struct Case { const char* what; uint64_t limit; Level level; const char* reason; };
    for (const Case& c : std::vector<Case>{
             {"fl", t.camera_max_age_ms, Level::DEFENSIVE, "fl"}, {"fr", t.camera_max_age_ms, Level::DEFENSIVE, "fr"},
             {"rl", t.camera_max_age_ms, Level::DEFENSIVE, "rl"}, {"rr", t.camera_max_age_ms, Level::DEFENSIVE, "rr"},
             {"map", t.map_max_age_ms, Level::STOP, "map"}, {"odometry", t.odometry_max_age_ms, Level::STOP, "pose"},
             {"arbiter", t.arbiter_max_age_ms, Level::STOP, "arbiter"}, {"link", t.link_max_age_ms, Level::STOP, "link"}}) {
        Rig r; r.run(200); r.off = {c.what};
        r.run(c.limit - c.limit % 20); CHECK(r.l == Level::NORMAL);         // up to its limit
        r.run(40); CHECK(r.l == c.level); CHECK(r.has(c.reason));           // and not after it
        r.off.clear(); r.step();
        if (c.level == Level::DEFENSIVE) {
            CHECK(r.l == Level::DEFENSIVE);
            r.run(t.normal_again_after_ms - 40); CHECK(r.l == Level::DEFENSIVE);
            r.run(80);
        }
        CHECK(r.l == Level::NORMAL);
    }
}

TEST(a_camera_that_reports_a_fault_is_lost_at_once_and_a_link_that_is_down_too) {
    Rig r; r.run(200);
    r.d.on_camera("rl", false, r.now); CHECK(r.d.evaluate(r.now) == Level::DEFENSIVE);
    Rig q; q.run(200); q.up = false; q.step(); CHECK(q.l == Level::STOP);
}

TEST(two_at_once) {
    const Table t = table();
    auto level = [&](std::set<std::string> off) { Rig r; r.run(200); r.off = std::move(off); r.run(t.link_max_age_ms + 100); return std::make_pair(r.l, r.d.reason()); };
    CHECK(level({"fl", "fr"}).first == Level::STOP); CHECK(level({"fl", "fr"}).second.find("ahead") != std::string::npos);
    CHECK(level({"rl", "rr"}).first == Level::STOP);       // more than max_lost, although the way ahead is seen
    CHECK(level({"fl", "rr"}).first == Level::STOP);
    CHECK(level({"rl", "map"}).first == Level::STOP);      // the worse one decides
    CHECK(level({"rl", "odometry"}).first == Level::STOP);
    // a STOP that ends while a camera is still lost leaves DEFENSIVE, not NORMAL
    Rig r; r.run(200); r.off = {"rl", "map"}; r.run(2000); r.off = {"rl"}; r.run(5000); CHECK(r.l == Level::DEFENSIVE);
}

TEST(a_flickering_camera_stays_defensive) {
    const Table t = table(); Rig r; r.run(200);
    int normal = 0, flips = 0; Level before = r.l;
    for (int i = 0; i < 20; ++i) {
        r.off = {"fl"}; r.run(t.camera_max_age_ms + 100); if (i == 0) before = r.l;
        r.off.clear();
        for (uint64_t e = r.now + t.normal_again_after_ms - 200; r.now < e;) { r.step(); normal += r.l == Level::NORMAL; flips += r.l != before; before = r.l; }
    }
    CHECK_EQ(normal, 0); CHECK_EQ(flips, 0);
    r.run(400); CHECK(r.l == Level::NORMAL);
}

TEST(refused_map_frames) {
    const Table t = table(); Rig r; r.run(200); r.off = {"map"};
    r.refused = uint64_t(t.map_refused_defensive) - 1; r.step(); CHECK(r.l == Level::NORMAL);
    r.refused++; r.step(); CHECK(r.l == Level::DEFENSIVE); CHECK(r.has("refuses"));
    r.run(t.map_max_age_ms + 40); CHECK(r.l == Level::STOP);
    r.off.clear(); r.run(t.normal_again_after_ms + 100); CHECK(r.l == Level::NORMAL);   // many refused long ago: past
    r.off = {"map"}; r.refused = 2; r.step(); r.off.clear(); r.step(); CHECK(r.l == Level::NORMAL);   // the map restarted
}

TEST(where_only_the_lost_camera_looks) {
    Rig r; r.run(200); CHECK(!r.d.only_lost_camera_sees(1.0, 1.5));
    r.off = {"fl"}; r.run(1000);
    CHECK(r.d.only_lost_camera_sees(1.0, 1.5)); CHECK(!r.d.only_lost_camera_sees(1.0, -1.5)); CHECK(!r.d.only_lost_camera_sees(1.2, 0));
}

TEST(a_stamp_ahead_of_the_clock_is_no_measurement) {
    Rig r; r.run(200); r.d.on_odometry(r.now + 5000); CHECK(r.d.evaluate(r.now) == Level::STOP);
    uint64_t m = 0;
    CHECK(measured_ms(5000000000ull, 5200000000ull, 7000, &m)); CHECK_EQ(m, uint64_t(6800));
    CHECK(measured_ms(5030000000ull, 5000000000ull, 7000, &m)); CHECK(!measured_ms(5100000000ull, 5000000000ull, 7000, &m));
}

TEST(a_table_with_a_hole_or_an_absurd_value_is_refused) {
    std::ifstream f(env("FAULT_TABLE")); const std::string good((std::istreambuf_iterator<char>(f)), {});
    const std::string p = env("TEST_TMPDIR") + "/t.json";
    auto loads = [&](const std::string& text) { { std::ofstream o(p); o << text; } Table t; std::string why; const bool ok = load_table(p, &t, &why); CHECK(ok == t.valid()); return ok; };
    CHECK(loads(good));
    int holes = 0;
    for (size_t i = good.find("_ms\": "); i != std::string::npos; i = good.find("_ms\": ", i + 1)) {
        std::string s = good; s[i + 1] = 'x'; CHECK(!loads(s)); ++holes;                     // a key misspelt
        s = good; s.insert(i + 6, "-"); CHECK(!loads(s));                                     // negative
        s = good; const size_t e = s.find_first_of(",}\n", i); s.replace(i + 6, e - i - 6, "0"); CHECK(!loads(s));
    }
    CHECK_EQ(holes, 9); CHECK(!loads("")); CHECK(!loads("{}"));
    DriveLevel d(Table{}, {}); CHECK(d.evaluate(1000) == Level::STOP); CHECK(d.reason() == "no fault table");
}

CHECK_MAIN()
