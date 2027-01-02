// Faults alone, then the three together.
#include "guard/chair_guard.hh"

#include "guard/world_for_tests.hh"
#include "test/check.hh"

using namespace guard;
using chair::CheckResult; using chair::Reason;
namespace num = chair::num;

namespace {
constexpr uint64_t kS = 1'000'000'000ull, kMs = 1'000'000ull;
Views belt(uint64_t t) {                                                 // four cameras, as on the chair: two ahead, two behind
    Views v; v.n = 4; const float yaw[4] = {0.6f, -0.6f, 2.4f, -2.4f};
    for (uint32_t i = 0; i < 4; ++i) v.v[i] = {i, yaw[i], 0.87f, t, true};
    return v;
}
struct F {
    FaultHandler h; uint64_t now = 10 * kS; chair::PoseAt pose; Views views; uint64_t map, tracks; uint32_t map_epoch = 1, tracks_epoch = 1;
    F() { fresh(); }
    void fresh() { pose.t_ns = now; pose.epoch = 1; views = belt(now - 80 * kMs); map = tracks = now - 60 * kMs; }
    Cap ask(float v = 0.8f, float w = 0) { return h.step(now, pose, map, map_epoch, views, tracks, tracks_epoch, v, w); }
};
}  // namespace

TEST(all_there_is_full_speed) { F f; const Cap c = f.ask(); CHECK_NEAR(c.v, num::speed_max, 1e-6); CHECK(c.fault == Fault::none); CHECK(c.reason() == Reason::none); CHECK(!c.hand_over); }

TEST(one_camera_old_or_lost_is_slow) {
    for (int cam = 0; cam < 4; ++cam) {
        F f; f.views.v[cam].t_ns = f.now - (cam < 2 ? 250 : 350) * kMs; CHECK_NEAR(f.ask().v, num::speed_slow, 1e-6); CHECK(f.ask().fault == Fault::camera_old);
        F g; g.views.v[cam].ok = false; CHECK_NEAR(g.ask().v, num::speed_slow, 1e-6); CHECK(g.ask().fault == Fault::camera_lost); CHECK(!g.ask().hand_over); CHECK(g.ask().reason() == Reason::fault);
    }
    F r; r.views.v[2].t_ns = r.now - 250 * kMs; CHECK(r.ask(0.8f).fault == Fault::none); CHECK(r.ask(-0.3f).fault == Fault::camera_old);     // behind is ahead when it goes back
    F b; b.views.v[3].t_ns = 0; CHECK(b.ask().fault == Fault::camera_lost);                                                     // never came
    F n; n.views.v[3].yaw = std::nanf(""); CHECK_NEAR(n.ask().v, num::speed_slow, 1e-6);
}

TEST(the_speed_comes_back_after_a_calm_time) {
    F f; f.views.v[2].ok = false; f.ask(); f.now += 100 * kMs; f.fresh(); CHECK_NEAR(f.ask().v, num::speed_slow, 1e-6);
    f.now += 600 * kMs; f.fresh(); CHECK_NEAR(f.ask().v, num::speed_max, 1e-6);
}

TEST(the_way_not_seen_stops_and_hands_over_until_somebody_starts_it) {
    F f; f.views.v[0].t_ns = f.now - 601 * kMs; const Cap c = f.ask();
    CHECK_EQ(c.v, 0.0f); CHECK(c.fault == Fault::way_unseen); CHECK(c.hand_over);
    f.now += 3 * kS; f.fresh(); CHECK_EQ(f.ask().v, 0.0f); CHECK(f.ask().hand_over);
    f.h.start(); CHECK_NEAR(f.ask().v, num::speed_max, 1e-6);
    F b; b.views.v[2].t_ns = b.now - 700 * kMs; CHECK(b.ask(0.8f).v > 0); CHECK_EQ(b.ask(-0.3f).v, 0.0f);                     // behind, and it goes back
    F s; s.views.v[0].t_ns = s.now - 700 * kMs; CHECK(s.ask(0, 0).v > 0); CHECK(!s.ask(0, 0).hand_over); CHECK_EQ(s.ask(0, 0.5f).v, 0.0f);
}

TEST(no_camera_at_all_stops) {
    F f; for (auto& v : f.views.v) v.ok = false; CHECK(f.ask().fault == Fault::all_cameras); CHECK(f.ask().reason() == Reason::fault); CHECK(f.ask().hand_over); CHECK_EQ(f.ask().v, 0.0f);
    // all of them only old, as the mapper tells it (not ok, and the picture older than its limit): slow, no hand-over; no camera only from view_age_stop
    F o; for (size_t i = 0; i < o.views.n; ++i) { o.views.v[i].ok = false; o.views.v[i].t_ns = o.now - (i < 2 ? 210 : 310) * kMs; }
    CHECK(o.ask().fault == Fault::camera_old); CHECK(!o.ask().hand_over); CHECK_NEAR(o.ask().v, num::speed_slow, 1e-6);
    F d; for (auto& v : d.views.v) { v.ok = false; v.t_ns = d.now - 610 * kMs; } CHECK(d.ask().hand_over); CHECK_EQ(d.ask().v, 0.0f);
    F n; n.views.n = 0; CHECK(n.ask(0, 0).fault == Fault::all_cameras); F m; m.views.n = 99; CHECK_EQ(m.ask().v, 0.0f);
}

TEST(pose_map_and_tracks_stop_at_once_and_hand_over_when_it_lasts) {
    const auto run = [](auto&& spoil, Fault want, Reason says) {
        F f; spoil(f); Cap c = f.ask(); CHECK_EQ(c.v, 0.0f); CHECK(c.fault == want); CHECK(c.reason() == says); CHECK(!c.hand_over);
        F g = f; g.now += 200 * kMs; g.fresh(); g.map_epoch = g.tracks_epoch = 1; CHECK(g.ask().v > 0);                               // one late message
        f.now += 650 * kMs; spoil(f); c = f.ask(); CHECK(c.hand_over); CHECK(c.reason() == says); CHECK_EQ(c.v, 0.0f);
    };
    run([](F& f) { f.fresh(); f.pose.t_ns = f.now - 201 * kMs; }, Fault::pose, Reason::no_pose);
    run([](F& f) { f.fresh(); f.pose.t_ns = f.now + kS; }, Fault::pose, Reason::no_pose);
    run([](F& f) { f.fresh(); f.tracks = f.now - 700 * kMs; }, Fault::tracks, Reason::no_tracks);
    run([](F& f) { f.fresh(); f.tracks_epoch = 9; }, Fault::tracks, Reason::no_tracks);
}

TEST(a_map_gone_stops_at_once_and_waits_for_a_person_after_four_seconds) {
    for (int why = 0; why < 2; ++why) {
        F f; const uint64_t t0 = f.now; Cap c;
        const auto ask = [&] { f.fresh(); if (why == 0) f.map = 0; if (why == 1) f.map_epoch = 2; return f.h.step(f.now, f.pose, f.map, f.map_epoch, f.views, f.tracks, f.tracks_epoch, 0.8f, 0); };
        for (; f.now < t0 + 3980 * kMs; f.now += 20 * kMs) { c = ask(); CHECK_EQ(c.v, 0.0f); CHECK(c.fault == Fault::map); CHECK(c.reason() == Reason::no_map); CHECK(!c.hand_over); }
        F back = f; back.fresh(); back.map_epoch = 1; CHECK(back.ask().v > 0);                 // it came back in time: nobody is needed
        f.now = t0 + 4000 * kMs; c = ask(); CHECK(c.hand_over); CHECK_EQ(c.v, 0.0f);
        f.fresh(); f.map_epoch = 1; CHECK_EQ(f.ask().v, 0.0f); CHECK(f.ask().hand_over); f.h.start(); CHECK(f.ask().v > 0);
    }
}

namespace {
struct G {                                                               // a straight way of 0.8 m/s over drawn ground
    drawn::Scene s; drawn::Map m; Seen in; const chair::Pose2* map_at = nullptr; ChairGuard g; uint64_t now = 10 * kS;
    void look(double t_plan = 0) {
        in.pose = chair::PoseAt{}; in.pose.t_ns = now; in.pose.epoch = 1; in.pose.p = s.chair; in.pose.v = float(s.v); in.pose.w = float(s.w);
        m.draw(s, map_at ? *map_at : s.chair, now - 60 * kMs, 1); in.map = m.view; in.views = belt(now - 80 * kMs);
        in.tracks = chair::Tracks{}; in.tracks.t_ns = now; in.tracks.epoch = 1; for (auto& p : s.people) in.tracks.t[in.tracks.n++] = p;
        chair::Plan& p = in.plan; p = chair::Plan{}; p.seq = 1; p.t_ns = now - uint64_t(t_plan * 1e9); p.epoch = 1; p.result = chair::PlanResult::good;
        for (int i = 0; i < 30; ++i) p.way[p.n_way++] = {0.1f * float(i), float(s.chair.x + 0.08 * i), float(s.chair.y), 0, 0.8f, 0};
        for (int i = 0; i < 10; ++i) p.stop[p.n_stop++] = {0.2f * float(i), float(s.chair.x), float(s.chair.y), 0, 0, 0};
    }
};
}  // namespace

TEST(together_it_drives_slows_and_stops) {
    G g; float v = 0;
    for (int i = 0; i < 100; ++i, g.now += 20 * kMs) { g.look(); const Out o = g.g.step(g.now, g.in, false); CHECK(o.check.result == CheckResult::passed); CHECK(o.on_way); v = o.v; g.s.v += std::clamp(double(o.v) - g.s.v, -0.02, 0.02); g.s.chair.x += g.s.v * 0.02; }
    CHECK_NEAR(v, 0.8, 0.1);
    // a wall across the way: it gets slower, and stands before it
    g.s.things.push_back(drawn::quad(g.s.chair.x + 3.0 + 0.5, 0, 0, 0.5, 2, chair::Cls::wall)); bool slower = false; double front = 0;
    for (int i = 0; i < 400; ++i, g.now += 20 * kMs) { g.look(); const Out o = g.g.step(g.now, g.in, false); slower |= o.share > 0 && o.share < 1; v = o.v; g.s.v += std::clamp(double(o.v) - g.s.v, -0.02, 0.02); g.s.chair.x += g.s.v * 0.02; front = g.s.chair.x + num::hull_front; }
    const double gap = g.s.things[0].p[1].x - front;
    std::printf("  stands %.2f m before the wall (the box is 0.10 m wider than the hull, a cell 0.10 m)\n", gap);
    CHECK(slower); CHECK(std::fabs(g.s.v) < 0.03); CHECK(gap > 0.07 && gap < 0.35);
}

// The map goes away: first its views are old (slow), then it is (stop). A new start after that must not stay slow for good.
TEST(a_new_start_is_not_slow_for_a_view_that_was_old_before_the_stop) {
    F f; f.fresh(); CHECK_NEAR(f.ask().v, num::speed_max, 1e-6);
    const Views last = f.views; const uint64_t map = f.map;
    for (int i = 0; i < 300; ++i) { f.now += 20 * kMs; f.fresh(); f.views = last; f.map = map; f.ask(); }
    CHECK(f.ask().hand_over); f.now += 20 * kMs; f.fresh(); f.h.start(); f.ask();
    for (int i = 0; i < 30; ++i) { f.now += 20 * kMs; f.fresh(); f.ask(); }
    CHECK_NEAR(f.ask().v, num::speed_max, 1e-6); CHECK(f.ask().fault == Fault::none);
    F g; g.fresh(); g.views.v[0].t_ns = g.now - 250 * kMs; g.ask(); g.h.start();      // old just now: the start does not take its half second away
    g.now += 20 * kMs; g.fresh(); CHECK_NEAR(g.ask().v, num::speed_slow, 1e-6);
}

TEST(together_faults_cap_and_stop) {
    G g; g.s.v = 0.8; g.g = ChairGuard{}; Out o;
    for (int i = 0; i < 60; ++i, g.now += 20 * kMs) { g.look(); o = g.g.step(g.now, g.in, false); }
    CHECK(o.v > 0.7f);
    g.look(); g.in.views.v[2].ok = false; o = g.g.step(g.now, g.in, false); CHECK_NEAR(o.v, num::speed_slow, 1e-5); CHECK(o.cap.fault == Fault::camera_lost);
    g.now += 20 * kMs; g.look(); g.in.map.t_ns = 0; o = g.g.step(g.now, g.in, false); CHECK_EQ(o.v, 0.0f); CHECK(o.check.result == CheckResult::stopped); CHECK(o.check.reason == Reason::no_map);
    G never; o = never.g.step(never.now, never.in, false); CHECK_EQ(o.v, 0.0f); CHECK_EQ(o.w, 0.0f); CHECK(o.check.result == CheckResult::stopped);
}

TEST(a_map_that_begins_anew_empty_stops_it_until_the_ground_is_seen_again) {
    // whoever makes the map was started again: the same frame, messages without a pause, and no cell seen
    for (const double speed : {0.0, 0.3, 0.8}) for (const float w : {0.0f, 0.5f, -1.0f}) {
        G g; g.s.v = speed; g.s.w = double(w) * speed; Out o; uint32_t seq = 1;
        const auto go = [&](bool seen) {
            g.look(); g.in.plan.seq = ++seq; for (auto& p : g.in.plan.way) { p.v = 0.8f; p.w = 0.8f * w; }
            if (!seen) { std::fill(g.m.cls.begin(), g.m.cls.end(), uint8_t(chair::Cls::unknown)); std::fill(g.m.use.begin(), g.m.use.end(), uint8_t(chair::Use::unknown)); std::fill(g.m.age.begin(), g.m.age.end(), uint8_t(255)); }
            o = g.g.step(g.now, g.in, false); g.now += 20 * kMs;
        };
        for (int i = 0; i < 300; ++i) { go(false); CHECK_EQ(o.v, 0.0f); CHECK_EQ(o.w, 0.0f); CHECK(o.check.reason == Reason::unknown_ground || (o.asked_v == 0 && o.asked_w == 0)); g.s.v = std::max(0.0, g.s.v - 0.02); g.s.w = 0; }
        for (int i = 0; i < 40; ++i) go(true);
        CHECK(o.v > 0.05f); CHECK(!o.cap.hand_over);                       // it goes on by itself
    }
}

TEST(by_hand_nothing_is_sent_and_it_warns) {
    G g; g.s.v = 0.8; g.s.things.push_back(drawn::quad(2.0, 0, 0, 0.5, 2, chair::Cls::floor, chair::Use::road)); g.look();
    const Out o = g.g.step(g.now, g.in, true);
    CHECK(o.check.result == CheckResult::warned); CHECK(o.check.reason == Reason::road); CHECK_EQ(o.v, 0.0f);
}

TEST(a_refusal_is_as_soft_as_it_can_be) {
    // at 0.8 m/s something comes up where it has to brake: it gets slower, no command is 0, and it goes on when the way is free
    G g; g.s.v = 0.8; Out o;
    for (int i = 0; i < 80; ++i, g.now += 20 * kMs) { g.look(); o = g.g.step(g.now, g.in, false); }
    CHECK_NEAR(o.v, 0.8, 0.02);
    const chair::Pose2 here = g.s.chair; g.map_at = &here;                // the map stays, or its cells would jump by their width
    const double x = g.s.chair.x + num::box_front + 0.8 * 0.14 + 0.32 + 0.011 + 0.12;
    g.s.things.push_back(drawn::quad(x + 0.5, 0, 0, 0.5, 2, chair::Cls::wall)); float last = o.v; int refused = 0;
    for (int i = 0; i < 25; ++i, g.now += 20 * kMs) {
        g.look(); o = g.g.step(g.now, g.in, false); refused += o.check.result != CheckResult::passed;
        CHECK(o.v > 0); last = o.v;
        g.s.v += std::clamp(double(o.v) - g.s.v, -0.02, 0.02); g.s.chair.x += g.s.v * 0.02;
    }
    CHECK(refused > 5); CHECK(last < 0.7f);
    g.s.things.clear(); g.look(); o = g.g.step(g.now, g.in, false); CHECK(o.share == 1); CHECK(o.v > last);       // the same plan, from the speed it has
}

TEST(after_a_full_stop_it_goes_on_from_the_speed_it_has) {
    G g; g.s.v = 0.8; Out o;
    for (int i = 0; i < 80; ++i, g.now += 20 * kMs) { g.look(); o = g.g.step(g.now, g.in, false); }
    g.s.people = {[&] { chair::Track t; t.id = 1; t.kind = chair::TrackKind::person; t.x = float(g.s.chair.x + 1.1); t.y = 0; t.radius = 0.2f; return t; }()};
    g.look(); o = g.g.step(g.now, g.in, false); CHECK_EQ(o.v, 0.0f); CHECK(o.check.reason == Reason::person);    // nothing is soft enough
    g.now += 20 * kMs; g.s.people.clear(); g.look(); o = g.g.step(g.now, g.in, false); CHECK(o.v > 0.75f); CHECK(o.on_way);
    // refused for longer than the next plan takes: that plan is over, a new one is not
    g.s.people = {[&] { chair::Track t; t.id = 1; t.x = float(g.s.chair.x + 1.1); t.y = 0; t.radius = 0.2f; return t; }()};
    for (int i = 0; i < 8; ++i) { g.now += 20 * kMs; g.look(); o = g.g.step(g.now, g.in, false); }
    CHECK(!o.on_way); g.now += 20 * kMs; g.look(); g.in.plan.seq = 2; o = g.g.step(g.now, g.in, false); CHECK(o.on_way);
}

CHECK_MAIN()
