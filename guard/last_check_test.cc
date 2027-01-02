// The last check: cases by hand, then drawn worlds with a second judge (world_for_tests.hh).
//   last_check_test [worlds [first seed]]
#include "guard/last_check.hh"

#include <chrono>
#include <cstdlib>
#include <cstring>
#include <limits>

#include "guard/world_for_tests.hh"
#include "test/check.hh"

using namespace drawn;
using guard::CheckSettings; using guard::LastCheck;

namespace {
constexpr uint64_t kNow = 50'000'000'000ull;
constexpr uint64_t ms(double m) { return uint64_t(m * 1e6); }
int g_worlds = 1000; unsigned g_seed = 1;

struct Q {                                                               // one question, all friendly
    Scene s; Map m; PoseAt pose; Tracks tracks; Nears nears; LastCheck check; uint64_t now = kNow;
    Q() { at({0, 0, 0}, 0, 0); }
    void at(Pose2 p, double v, double w) { s.chair = p; s.v = v; s.w = w; }
    void make(Pose2 map_at = {}) {
        pose = PoseAt{}; pose.t_ns = now; pose.epoch = 7; pose.p = s.chair; pose.v = float(s.v); pose.w = float(s.w);
        m.draw(s, map_at, now - ms(100), 7);
        tracks = Tracks{}; tracks.t_ns = now; tracks.epoch = 7;
        for (const auto& t : s.people) tracks.t[tracks.n++] = t;
        for (const auto& b : s.before) check.sent(now + int64_t(b.t * 1e9), float(b.v), float(b.w));
    }
    Check ask(double v, double w, bool hand = false) { LastCheck c = check; return c.check(now, pose, m.view, tracks, nears, float(v), float(w), hand); }
    bool passes(double v, double w) { return ask(v, w).result == CheckResult::passed; }
};
Track person(double x, double y, double vx = 0, double vy = 0, double sigma = 0) {
    Track t; t.id = 1; t.kind = TrackKind::person; t.x = float(x); t.y = float(y); t.vx = float(vx); t.vy = float(vy); t.p_xx = t.p_yy = float(sigma * sigma); t.radius = 0.25f; t.looks = 9;
    return t;
}
// from a stand, a command of v held for 20 ms and the stop: some millimetres; at speed v: what it really needs
double stop_way(double v) { return v * (num::brake_delay + 0.04) + v * v / 2 / num::decel_sure + 0.15 * 0.15 / 2 - 0.0008; }                   // and the soft end of it
const double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

TEST(free_ground_passes_and_says_so) {
    Q q; q.at({1, 2, 0.5}, 1.0, 0.2); q.make({1, 2, 0.4});
    const Check c = q.ask(1.0, 0.2);
    CHECK(c.result == CheckResult::passed); CHECK(c.reason == Reason::none); CHECK_NEAR(c.map_age_ms, 100, 0.1); CHECK_NEAR(c.pose_age_ms, 0, 0.1);
}

TEST(a_thing_ahead_stops_it_at_the_stopping_way_and_not_before) {
    for (double v : {0.2, 0.5, 0.8, 1.2, 1.5})
        for (double more : {-0.03, 0.03}) {
            const double x = num::box_front + stop_way(v) + more;
            // the cell's near face, so that only the way counts
            Q q; q.at({0, 0, 0}, v, 0); q.s.things.push_back(quad(x + 1.05, 0, 0, 1.0, 0.3, Cls::wall)); q.make({x - std::round(x * 10) / 10, 0, 0});
            const Check c = q.ask(v, 0);
            CHECK_EQ(c.result == CheckResult::passed, more > 0);
            if (more < 0) { CHECK(c.reason == Reason::thing); CHECK(c.x > num::box_front && c.x < x + 0.2); }
        }
}

TEST(what_is_not_pavement_that_was_seen_is_not_free) {
    struct Case { Cls c; Use u; bool seen; Reason why; };
    for (const Case& k : {Case{Cls::floor, Use::road, true, Reason::road}, {Cls::floor, Use::bike_lane, true, Reason::road}, {Cls::floor, Use::crosswalk, true, Reason::crossing},
                          {Cls::floor, Use::unknown, true, Reason::unknown_ground}, {Cls::floor, Use::terrain, true, Reason::unknown_ground}, {Cls::floor, Use::sidewalk, false, Reason::unknown_ground},
                          {Cls::unknown, Use::sidewalk, true, Reason::unknown_ground}, {Cls::kerb, Use::sidewalk, true, Reason::step}, {Cls::stairs_or_drop, Use::sidewalk, true, Reason::step},
                          {Cls(77), Use::sidewalk, true, Reason::unknown_ground}, {Cls::floor, Use(88), true, Reason::unknown_ground}, {Cls::glass, Use::sidewalk, true, Reason::thing},
                          {Cls::person, Use::sidewalk, true, Reason::person}}) {
        Q q; q.at({0, 0, 0}, 0.8, 0); q.s.things.push_back(quad(2.2, 0, 0, 1.0, 3.0, k.c, k.u, k.seen)); q.make();
        if (k.c == Cls::unknown) for (size_t i = 0; i < q.m.cls.size(); ++i) if (q.m.cls[i] != uint8_t(Cls::floor)) q.m.cls[i] = 0;
        const Check c = q.ask(0.8, 0);
        CHECK(c.result == CheckResult::stopped); CHECK(c.reason == k.why);
    }
}

TEST(beyond_the_edge_of_the_map_nothing_is_known) {
    Q q; q.at({7.0, 0, 0}, 0.3, 0); q.make(); CHECK(q.ask(0.3, 0).reason == Reason::unknown_ground);
    Q b; b.at({40, 0, 0}, 0.3, 0); b.make(); CHECK(b.ask(0.3, 0).reason == Reason::unknown_ground); CHECK(b.passes(0, 0) == false);   // it rolls on, whatever it is told
    b.at({40, 0, 0}, 0, 0); b.make(); CHECK(b.passes(0, 0));
}

TEST(old_missing_or_foreign_input_stops) {
    const auto stops = [](Reason why, auto&& change) {
        Q q; q.at({0, 0, 0}, 0.5, 0); q.make(); CHECK(q.passes(0.5, 0)); change(q);
        const Check c = q.ask(0.5, 0);
        CHECK(c.result == CheckResult::stopped); CHECK(c.reason == why);
        const Check h = q.ask(0.5, 0, true);
        CHECK(h.result == CheckResult::warned); CHECK(h.reason == why);
    };
    stops(Reason::no_pose, [](Q& q) { q.pose.t_ns = 0; });
    stops(Reason::no_pose, [](Q& q) { q.pose.t_ns -= ms(1000 * num::pose_age_max + 1); });
    stops(Reason::no_pose, [](Q& q) { q.pose.t_ns += ms(30); });                          // from the future
    stops(Reason::no_map, [](Q& q) { q.pose.epoch = 8; });
    stops(Reason::no_pose, [](Q& q) { q.pose.p.x = kNaN; });
    stops(Reason::no_pose, [](Q& q) { q.pose.v = float(kNaN); });
    stops(Reason::no_pose, [](Q& q) { q.pose.sigma_xy = -1; });
    stops(Reason::no_pose, [](Q& q) { q.pose.sigma_xy = 5; });
    stops(Reason::no_map, [](Q& q) { q.m.view = MapView{}; });
    stops(Reason::no_map, [](Q& q) { q.m.view.t_ns = q.now - ms(1000 * num::view_age_stop + 1); });
    stops(Reason::no_map, [](Q& q) { q.m.view.t_ns = q.now + ms(30); });
    stops(Reason::no_map, [](Q& q) { q.m.view.epoch = 6; });
    stops(Reason::no_map, [](Q& q) { q.m.view.pose.heading = kNaN; });
    stops(Reason::no_map, [](Q& q) { q.m.view.res = float(kNaN); });
    stops(Reason::no_tracks, [](Q& q) { q.tracks.t_ns = 0; });
    stops(Reason::no_tracks, [](Q& q) { q.tracks.t_ns -= ms(1000 * num::view_age_stop + 1); });
    stops(Reason::no_tracks, [](Q& q) { q.tracks.epoch = 6; });
    stops(Reason::no_tracks, [](Q& q) { q.tracks.n = 33; });
    stops(Reason::no_tracks, [](Q& q) { q.tracks.n = 1; q.tracks.t[0] = person(5, 5); q.tracks.t[0].vx = float(kNaN); });
    stops(Reason::fault, [](Q& q) { q.nears.n = 17; });
    Q q; q.make();
    for (auto [v, w] : {P{kNaN, 0}, P{0, kNaN}, P{2.0, 0}, P{0.5, 3.0}}) CHECK(q.ask(v, w).reason == Reason::fault);
}

TEST(by_hand_it_only_warns_and_says_what_for) {
    Q q; q.at({0, 0, 0}, 0.8, 0); q.s.things.push_back(quad(2.0, 0, 0, 0.7, 2, Cls::floor, Use::road)); q.make();
    const Check c = q.ask(0.8, 0, true);
    CHECK(c.result == CheckResult::warned); CHECK(c.reason == Reason::road);
    CHECK(q.ask(0, 2.5, true).reason != Reason::fault);                  // a person may turn faster than the chair would
}

TEST(too_near_it_may_go_away_and_along_but_not_nearer) {
    Q q; q.s.things.push_back(quad(0, 1.37, 0, 6, 1.0, Cls::wall)); q.make({0, 0.065, 0});              // its face 0.05 m from the hull's left side, its cells 0.045
    CHECK(q.passes(0.5, 0)); CHECK(q.passes(-0.3, 0));
    Q m; m.s = q.s; m.s.v = 0.5; m.s.w = 0.6; m.make({0, 0.065, 0});
    CHECK(!m.passes(0.5, 0.6)); CHECK(m.ask(0.5, 0.6).reason == Reason::thing);
    m.s.w = -0.06; m.make({0, 0.065, 0}); CHECK(m.passes(0.5, -0.06));                                      // the tail swings 9 mm at most, with the turn kept while it brakes
    m.s.w = -0.2; m.make({0, 0.065, 0}); CHECK(!m.passes(0.5, -0.2));
    // in front: back only
    Q f; f.s.things.push_back(quad(0.9 + 0.5, 0, 0, 0.5, 1, Cls::wall)); f.make({0.9, 0, 0}); f.at({0, 0, 0}, 0, 0);
    Q r = f; r.at({0, 0, 0}, 0.3, 0); r.make({0.9, 0, 0}); CHECK(!r.passes(0.3, 0));
    Q b = f; b.at({0, 0, 0}, -0.3, 0); b.make({0.9, 0, 0}); CHECK(b.passes(-0.3, 0));
}

TEST(along_a_wall_whose_cells_reach_under_the_hull_it_needs_a_person) {
    // what the map cannot tell from a wall at the hull; the next cell of it would come under the hull, too
    Q q; q.s.things.push_back(quad(0, 1.37, 0, 6, 1.0, Cls::wall)); q.make({0, 0, 0});
    CHECK(!q.passes(0.5, 0)); CHECK(q.ask(0.5, 0, true).result == CheckResult::warned); CHECK(q.passes(0, 0));
}

TEST(a_cell_that_reaches_under_the_hull_does_not_hold_it) {
    Q q; q.at({0, 0, 0}, -0.3, 0); q.s.things.push_back(quad(0.87 + 0.5, 0, 0, 0.5, 1, Cls::furniture)); q.make({0, 0, 0});     // the thing at 0.87, its cell from 0.80 on
    CHECK(q.passes(-0.3, 0)); q.at({0, 0, 0}, 0.3, 0); q.make(); CHECK(!q.passes(0.3, 0));
    Q on; on.at({0, 0, 0}, -0.3, 0); on.s.things.push_back(quad(0.3, 0, 0, 0.3, 1, Cls::floor, Use::road)); on.make();          // it stands on a road: no move by itself
    CHECK(!on.passes(-0.3, 0)); CHECK(!on.passes(0.3, 0));
}

TEST(half_braking_still_keeps_the_hull_off_the_road) {
    const double v = 1.2, full = num::box_front + stop_way(v), weak = num::hull_front + v * 0.14 + v * v;
    CHECK(weak > full + 0.3);
    Q r; r.at({0, 0, 0}, v, 0); r.s.things.push_back(quad(full + 0.15 + 2, 0, 0, 2, 3, Cls::floor, Use::road)); r.make(); CHECK(!r.passes(v, 0));
    Q t; t.at({0, 0, 0}, v, 0); t.s.things.push_back(quad(full + 0.15 + 2, 0, 0, 2, 3, Cls::wall)); t.make(); CHECK(t.passes(v, 0));
    Q f; f.at({0, 0, 0}, v, 0); f.s.things.push_back(quad(weak + 0.12 + 2, 0, 0, 2, 3, Cls::floor, Use::road)); f.make(); CHECK(f.passes(v, 0));
}

TEST(getting_out_is_always_possible) {
    // one thing in the driving box, anywhere round the outline: of 78 ways to go, every one on which the outline gets no
    // nearer to its cells and which brings nothing new into the box passes; and there is such a way
    std::mt19937 r(5); int ways_out = 0, held = 0, none = 0, places = 0;
    for (int i = 0; i < 400; ++i) {
        Q q; q.at({0, 0, 0}, 0, 0);
        const double x = std::uniform_real_distribution<double>(-0.3, 1.0)(r), y = std::uniform_real_distribution<double>(-0.5, 0.5)(r);
        q.s.things.push_back(quad(x, y, 0.3, 0.02, 0.02, Cls::other_obstacle)); q.make({0.03, 0.02, 0.1});
        const auto cells = q.m.cells(3); bool in = false, under = false;
        for (const auto& c : cells) { in |= overlap(outline({}, kBoxB), c.p); under |= overlap(outline({}, {kHullB.f + 0.003, kHullB.r + 0.003, kHullB.s + 0.003}), c.p); }
        if (!in || under) continue;
        ++places; int out = 0;
        for (int a = -2; a <= 3; ++a) for (int b = -6; b <= 6; ++b) {
            const double v = 0.1 * a, w = 0.1 * b; if (a == 0) continue;
            bool away = true;
            for (const Turns& h : {Turns{}, Turns{num::turn_accel_max, 1}, Turns{2 * num::decel_sure / num::track, 0}}) {
                if (!away) break;
                const auto way = drive(q.s, v, w, 0.02, 1, h);
                for (const auto& c : cells) {
                    double was = -1;
                    for (const auto& s : way) {
                        double d = 1e9;
                        for (const P& p : c.p) d = std::min(d, to_disc(s.p, kHullB, p.x, p.y));
                        const Pose2 to = inverse(s.p); std::vector<P> seen; for (const P& p : c.p) { const Pose2 m = compose(to, {p.x, p.y, 0}); seen.push_back({m.x, m.y}); }
                        for (const P& p : {P{kHullB.f, kHullB.s}, P{kHullB.f, -kHullB.s}, P{-kHullB.r, kHullB.s}, P{-kHullB.r, -kHullB.s}})
                            for (size_t e = 0; e < 4; ++e) {
                                const P &m = seen[e], &n = seen[(e + 1) % 4]; const double ux = n.x - m.x, uy = n.y - m.y, t = std::clamp(((p.x - m.x) * ux + (p.y - m.y) * uy) / (ux * ux + uy * uy), 0.0, 1.0);
                                d = std::min(d, std::hypot(m.x + t * ux - p.x, m.y + t * uy - p.y));
                            }
                        if (was < 0) was = d; else if (d < was - 1e-6) { away = false; break; }
                    }
                    if (!away) break;
                    if (!overlap(outline({}, kBoxB), c.p) && touches(way, kBoxB, {c})) away = false;
                }
            }
            if (!away) continue;
            ++ways_out; ++out; const bool pass = q.passes(v, w); held += !pass;
            if (!pass && std::getenv("SHOW")) std::printf("  thing %.3f %.3f: %.1f %.1f is held\n", x, y, v, w);
        }
        none += out == 0;
    }
    std::printf("  %d places, %d ways out, %d held, %d places without one\n", places, ways_out, held, none);
    CHECK(places > 50); CHECK_EQ(held, 0); CHECK_EQ(none, 0);
}

TEST(the_chairs_own_shape_only_when_it_parks_and_creeps) {
    // a thing beside its way: from `from` ahead of the axle on, `off` from the middle, its cells just so
    const auto ask = [](double from, double off, double v, bool parks, bool on) {
        CheckSettings set; set.tight_parking = on; LastCheck c(set); Q q; q.at({0, 0, 0}, v, 0); q.s.things.push_back(quad(from + 0.5 + 1e-6, off + 0.1 + 1e-6, 0, 0.5, 0.1, Cls::wall));
        q.make({from - std::round(from * 10) / 10, off - std::round(off * 10) / 10, 0});
        return c.look(q.now, q.pose, q.m.view, q.tracks, q.nears, float(v), 0, parks).result == CheckResult::passed;
    };
    CHECK(!ask(0.96, 0.40, 0.15, true, false)); CHECK(!ask(0.96, 0.40, 0.15, false, true)); CHECK(ask(0.96, 0.40, 0.15, true, true));
    CHECK(!ask(0.96, 0.40, 0.4, true, true));                            // it parks, and does not creep
    CHECK(!ask(0.91, 0.36, 0.15, true, true));                           // nearer beside than 0.05 m
    CHECK(ask(0.85, 0.40, 0.15, true, true)); CHECK(!ask(0.82, 0.40, 0.15, true, true));                       // where a caster may stand across
    // a person is a person, and the numbers never make it wider than the box
    CheckSettings set; set.tight_parking = true; LastCheck c(set); Q q; q.at({0, 0, 0}, 0.2, 0); q.s.people = {person(num::box_front + 0.2 * 0.12 + 0.02 + 0.24, 0)}; q.make();
    CHECK(c.look(q.now, q.pose, q.m.view, q.tracks, q.nears, 0.2f, 0, true).reason == Reason::person);
}

TEST(behind_it_people_have_person_stop_too) {
    const double at = num::hull_rear + num::person_stop + 0.25 + stop_way(0.3);
    Q q; q.at({0, 0, 0}, -0.3, 0); q.s.people = {person(-at + 0.004, 0)}; q.make(); CHECK(q.ask(-0.3, 0).reason == Reason::person);
    q.s.people = {person(-at - 0.004, 0)}; q.make(); CHECK(q.passes(-0.3, 0));
}

TEST(turning_on_the_spot_sweeps_its_corners) {
    // the front corner swings out to 1.05 m; a post beside the front at 0.60 m
    Q q; q.at({0, 0, 0}, 0, 0.8); q.s.things.push_back(quad(0.75, 0.62, 0, 0.03, 0.03, Cls::other_obstacle)); q.make();
    CHECK(!q.passes(0, 0.8)); CHECK(q.ask(0, 0.8).reason == Reason::thing);
    q.at({0, 0, 0}, 0, -0.8); q.make(); CHECK(q.passes(0, -0.8));
}

TEST(people_by_where_they_can_be) {
    const auto at = [](double v, Track t) { Q q; q.at({0, 0, 0}, v, 0); q.s.people = {t}; q.make(); return q.ask(v, 0); };
    const double edge = num::box_front + stop_way(0.8) + 0.25;
    CHECK(at(0.8, person(edge - 0.02, 0)).reason == Reason::person); CHECK(at(0.8, person(edge + 0.02, 0)).result == CheckResult::passed);
    CHECK(at(0.8, person(edge + 0.5, 0, -1.3)).result == CheckResult::stopped);                                // comes towards it
    CHECK(at(0.8, person(edge + 0.02, 0, 1.3)).result == CheckResult::passed);                                 // goes ahead, and may stop
    CHECK(at(0.8, person(1.2, 1.2, 0, -1.3)).result == CheckResult::stopped);                                  // crosses
    CHECK(at(0.8, person(1.2, 1.2, 0, 1.3)).result == CheckResult::passed);
    CHECK(at(0.8, person(-1.0, 0, 1.4)).result == CheckResult::passed);                                        // comes from behind: standing would not help
    CHECK(at(0.8, person(edge + 0.02, 0, 0, 0, 0.2)).result == CheckResult::stopped);                          // not sure where
    Track car = person(1.5, 0); car.kind = TrackKind::vehicle; CHECK(at(0.8, car).reason == Reason::traffic);
}

TEST(a_person_very_near_lets_it_go_away) {
    for (double x : {1.12, 1.0, 0.9}) {                                  // 0.02 m before the hull; touching; nearer still
        Q q; q.s.people = {person(x, 0)}; q.at({0, 0, 0}, 0.2, 0); q.make(); CHECK(!q.passes(0.2, 0));
        q.at({0, 0, 0}, -0.2, 0); q.make(); CHECK(q.passes(-0.2, 0));
    }
    Q q; q.at({0, 0, 0}, 0.3, 0); q.s.people = {person(0.3, 0.69)}; q.make(); CHECK(q.passes(0.3, 0));           // beside it, 0.12 m off
    q.s.people = {person(0.3, 0.62)}; q.make(); CHECK(!q.passes(0.3, 0)); CHECK(q.passes(0, 0) == false);                 // nearer than person_stop, along it is not away
}

TEST(one_who_overtakes_while_it_turns) {
    // from a run among drawn walkers: it turned left at 0.8 m/s before somebody who came from behind on its left. What was not
    // sure of his place once made him 'touch' the standing chair, and that excused all that came after
    Q q; q.at({0, 0, 0}, 0.77, 0.88); q.s.people = {person(-0.38, 0.52, 1.13, 0.23, 0.05)}; q.s.people[0].sigma_v = 0.1f;
    for (int k = 6; k > 0; --k) q.s.before.push_back({-0.02 * k, 0.85, 1.0});
    q.make(); CHECK(!q.passes(0.89, 1.0)); CHECK(q.ask(0.89, 1.0).reason == Reason::person);
}

TEST(one_behind_the_corner_while_it_backs) {
    // from another: it backed for 0.4 s while somebody 0.05 m off went round its rear corner, and touched him
    for (double y : {0.59, 0.5, 0.3}) for (double vx : {-0.4, 0.0, 0.4}) for (double v : {-0.05, -0.2, -0.4}) for (double w : {-0.3, 0.0, 0.3}) {
        const double x = y > 0.55 ? -0.1 : -0.159 - 0.27;
        Q q; q.at({0, 0, 0}, v, w); q.s.people = {person(x, y > 0.55 ? 0.32 + 0.3 : y, vx, -0.3, 0.05)}; q.make();
        CHECK(!q.passes(v, w));
    }
}

TEST(the_cells_of_a_person_who_is_followed_are_not_a_second_one) {
    Q q; q.at({0, 0, 0}, 0.5, 0); q.s.things.push_back(quad(1.25, 0, 0, 0.14, 0.1, Cls::person, Use::sidewalk)); q.make();
    CHECK(q.ask(0.5, 0).reason == Reason::person);                       // nobody follows whoever stood there
    Q t = q; t.m.view.cls = t.m.cls.data(); t.m.view.use = t.m.use.data(); t.m.view.age = t.m.age.data();
    t.tracks.n = 1; t.tracks.t[0] = person(1.25, 0.8, 0, 5.0);       // went aside since
    CHECK(t.ask(0.5, 0).result == CheckResult::passed);
}

TEST(near_field) {
    const auto near = [](NearKind k, double range, double drop = 0) { Near r; r.kind = k; r.ok = true; r.x = 0.85f; r.half_fov = 0.2f; r.range = float(range); r.drop = float(drop); r.t_ns = kNow - ms(20); return r; };
    const auto ask = [](double v, Near r) { Q q; q.at({0, 0, 0}, v, 0); q.make(); q.nears.n = 1; q.nears.r[0] = r; return q.ask(v, 0); };
    CHECK(ask(0.5, near(NearKind::thing, 0)).result == CheckResult::passed);
    CHECK(ask(0.5, near(NearKind::thing, 0.25)).reason == Reason::thing);
    CHECK(ask(0.5, near(NearKind::thing, 1.0)).result == CheckResult::passed);
    CHECK(ask(-0.3, near(NearKind::thing, 0.05)).result == CheckResult::passed);
    CHECK(ask(0.5, near(NearKind::edge, 0.25, 0.3)).reason == Reason::step);
    CHECK(ask(0.5, near(NearKind::edge, 0.25, 0.01)).result == CheckResult::passed);          // a step it takes
    CHECK(ask(0.5, near(NearKind::edge, 0.25, kNaN)).result == CheckResult::stopped);
    CHECK(ask(0.5, near(NearKind::touch, 0.01)).result == CheckResult::stopped); CHECK(ask(-0.3, near(NearKind::touch, 0.01)).result == CheckResult::passed);
    // silent: its own sector is not seen, the others are as the map says; none fitted: nothing changes
    for (int how = 0; how < 3; ++how) {
        Near s = near(NearKind::thing, 0);
        if (how == 0) s.ok = false; else if (how == 1) s.t_ns -= ms(400); else s.range = float(kNaN);
        CHECK(ask(0.5, s).reason == Reason::unknown_ground); CHECK(ask(-0.3, s).result == CheckResult::passed);
    }
    Near lost = near(NearKind::thing, 0); lost.x = float(kNaN); CHECK(ask(0.5, lost).result == CheckResult::stopped);
}

TEST(the_commands_on_their_way_count) {
    // it stands; 1.5 m/s was let through for 100 ms: that it will do, whatever comes now
    Q q; for (int i = 5; i > 0; --i) q.s.before.push_back({-0.02 * i, 1.5, 0});
    q.s.things.push_back(quad(0.95 + 0.012 + 0.5, 0, 0, 0.5, 1, Cls::wall)); q.make({0.957, 0, 0});
    Q still; still.s.things = q.s.things; still.make({0.957, 0, 0});
    CHECK(still.passes(0.3, 0)); CHECK(!q.passes(0.3, 0));
}

// ---- drawn worlds --------------------------------------------------------------------------------------------------------
namespace {
double uni(std::mt19937& r, double a, double b) { return std::uniform_real_distribution<double>(a, b)(r); }
bool one_in(std::mt19937& r, double n) { return uni(r, 0, n) < 1; }

Scene draw(std::mt19937& r, double crowd) {
    Scene s; s.chair = {uni(r, -3, 3), uni(r, -3, 3), uni(r, -3.1, 3.1)};
    if (!one_in(r, 5)) { s.v = one_in(r, 6) ? uni(r, -0.5, 0) : uni(r, 0, 1.5); s.w = one_in(r, 2) ? 0 : uni(r, -1, 1); }
    const auto rel = [&](double x, double y) { return compose(s.chair, {x, y, 0}); };
    const int n = int(uni(r, 0, 4));
    for (int i = 0; i < n; ++i) {
        const Pose2 o = rel(uni(r, -1.5, 3.5), uni(r, -2, 2)); const double a = uni(r, -3.1, 3.1);
        switch (int(uni(r, 0, 5))) {
            case 0: s.things.push_back(quad(o.x, o.y, a, uni(r, 1, 6), uni(r, 0.03, 0.2), Cls::wall)); break;
            case 1: s.things.push_back(quad(o.x, o.y, a, uni(r, 0.02, 0.2), uni(r, 0.02, 0.2), Cls::other_obstacle)); break;
            case 2: s.things.push_back(quad(o.x + 6.5 * std::cos(a), o.y + 6.5 * std::sin(a), a, 5.5, 8, Cls::floor, Use::road)); break;
            case 3: s.things.push_back(quad(o.x, o.y, a, uni(r, 0.1, 1.0), uni(r, 0.1, 1.0), Cls::floor, Use::unknown, false)); break;
            default: s.things.push_back(quad(o.x, o.y, a, 6, 0.02, Cls::kerb)); break;
        }
    }
    // what lies under the hull already is kept in one world of ten: it says little
    if (!one_in(r, 10)) s.things.erase(std::remove_if(s.things.begin(), s.things.end(), [&](const Poly& p) { return overlap(outline(s.chair, kHullB), p.p); }), s.things.end());
    const int m = crowd > 0 ? std::poisson_distribution<int>(crowd * 30)(r) : one_in(r, 2) ? 0 : int(uni(r, 1, 6));
    for (int i = 0; i < std::min(m, 32); ++i) {
        const Pose2 o = rel(uni(r, -2.0, 4.0), uni(r, -2.5, 2.5)); const double a = uni(r, -3.1, 3.1), v = one_in(r, 3) ? 0 : uni(r, 0.3, 1.6);
        s.people.push_back(person(o.x, o.y, v * std::cos(a), v * std::sin(a), 0)); s.people.back().radius = float(uni(r, 0.2, 0.3)); s.people.back().id = uint32_t(i + 1);
        if (one_in(r, 2)) { s.people.back().p_xx = s.people.back().p_yy = float(std::pow(uni(r, 0, 0.1), 2)); s.people.back().sigma_v = float(uni(r, 0, 0.2)); }
    }
    if (!one_in(r, 10)) s.people.erase(std::remove_if(s.people.begin(), s.people.end(), [&](const Track& t) { return to_disc(s.chair, kHullB, t.x, t.y) <= double(t.radius); }), s.people.end());
    return s;
}
}  // namespace

TEST(drawn_worlds_nothing_passes_that_the_second_judge_sees_touching) {
    int passed = 0, refused = 0, near = 0, bad = 0, worse = 0, no_reason = 0;
    int by[6] = {}; double us = 0; long calls = 0;
    const auto t0 = std::chrono::steady_clock::now();
    const auto cpu = [] { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return double(t.tv_sec) * 1e6 + double(t.tv_nsec) * 1e-3; };
    for (int i = 0; i < g_worlds; ++i) {
        std::mt19937 r(g_seed + unsigned(i));
        Q q; q.s = draw(r, 0);
        const double v = one_in(r, 3) ? uni(r, -0.5, 1.5) : std::clamp(q.s.v + uni(r, -0.1, 0.1), -1.5, 1.5), w = one_in(r, 3) ? uni(r, -1, 1) : std::clamp(q.s.w + uni(r, -0.1, 0.1), -1.0, 1.0);
        const double pv = std::clamp(q.s.v + uni(r, -0.2, 0.2), -1.5, 1.5), pw = std::clamp(q.s.w + uni(r, -0.2, 0.2), -1.0, 1.0);
        for (int k = 5; k > 0; --k) q.s.before.push_back({-0.02 * k, pv, pw});
        q.make({q.s.chair.x + uni(r, -0.3, 0.3), q.s.chair.y + uni(r, -0.3, 0.3), q.s.chair.heading + uni(r, -0.3, 0.3)});
        const double a = cpu();
        Check c; for (int k = 0; k < 4; ++k) c = q.check.look(q.now, q.pose, q.m.view, q.tracks, q.nears, float(v), float(w));
        us += cpu() - a; calls += 4;
        const bool pass = c.result == CheckResult::passed;
        // as assumed, by the wheels, as fast as the wheels can, and somewhere between
        const double gone = 2 * num::decel_sure / num::track;
        const Turns how[4] = {{num::turn_accel_max, 0, 0.15}, {num::turn_accel_max, 1, 0.15}, {gone, 0, 0.15}, {uni(r, num::turn_accel_max, gone), uni(r, 0, 1), uni(r, 0, 0.15)}};
        std::vector<std::vector<Step>> ways; for (const Turns& h : how) ways.push_back(drive(q.s, v, w, 0.02, 1.0, h));
        const auto& way = ways[0]; const auto still = std::vector<Step>{way.front()};
        // too near already: judged is the hull, and by what it does not touch yet
        const bool close = touches(still, kBoxB, q.m.cells(3)) || [&] { for (auto& t : q.s.people) if (to_disc(q.s.chair, kBoxB, t.x, t.y) <= double(t.radius) + 2 * std::sqrt(double(t.p_xx))) return true; return false; }();
        near += close;
        if (pass) {
            ++passed;
            // a thing lies somewhere in its cells: of one that reaches under the hull already nothing more is known
            std::vector<Poly> others = q.s.things;
            if (close) { others.clear(); for (const auto& t : q.m.cells(6)) if (!overlap(outline(q.s.chair, {kHullB.f + 0.002, kHullB.r + 0.002, kHullB.s + 0.002}), t.p)) others.push_back(t); }
            if (std::getenv("SHOW")) for (double less : {0.0, 0.0005, 0.001, 0.002, 0.005, 0.02}) {
                Body b = close ? kHullB : kBoxB; b.f -= less; b.r -= less; b.s -= less;
                for (const auto& o : ways) {
                    const bool t = touches(o, b, others), m = meets(o, b, q.s.people);
                    if (t || m) std::printf("    %s by more than %.4f, turning as in case %d\n", t ? "a thing" : "a person", less, int(&o - ways.data()));
                }
            }
            int at = -1; for (int k = 0; k < 4; ++k) if (touches(ways[size_t(k)], close ? kHullB : kBoxB, others) || meets(ways[size_t(k)], close ? kHullB : kBoxB, q.s.people)) at = k;
            if (at >= 0) { ++bad; std::printf("  turning as in case %d:\n", at); std::printf("  seed %u: passed, and it touches (%s)\n", g_seed + unsigned(i), close ? "too near before" : "free before"); }
            // what the map calls a road or a kerb; where it says "not seen" nobody can know
            std::vector<Poly> road; for (const auto& t : q.m.cells(6)) if ((t.cls == Cls::kerb || (t.cls == Cls::floor && t.use != Use::sidewalk && t.seen)) && !overlap(outline(q.s.chair, {kHullB.f + 0.002, kHullB.r + 0.002, kHullB.s + 0.002}), t.p)) road.push_back(t);
            if (std::getenv("SHOW")) for (double less : {0.0, 0.0005, 0.001, 0.002, 0.005, 0.02}) {
                Body b = kHullB; b.f -= less; b.r -= less; b.s -= less;
                if (touches(drive(q.s, v, w, 0.02, 0.5), b, road)) std::printf("    half braking by more than %.4f\n", less);
            }
            if (touches(drive(q.s, v, w, 0.02, 0.5), kHullB, road) || touches(drive(q.s, v, w, 0.02, 0.5, how[1]), kHullB, road)) { ++worse; std::printf("  seed %u: passed, and with half the braking it is on the road\n", g_seed + unsigned(i)); }
            continue;
        }
        ++refused; no_reason += c.reason == Reason::none || guard::blind(c.reason);
        const auto any = [&](auto&& f) { for (int k = 0; k < 3; ++k) if (f(ways[size_t(k)])) return true; return false; };
        if (any([&](const auto& o) { return touches(o, kBoxB, q.s.things) || meets(o, kBoxB, q.s.people, true); })) { ++by[0]; continue; }
        std::vector<Poly> road; for (const auto& t : q.m.cells(6)) if (t.cls == Cls::kerb || t.use == Use::road) road.push_back(t);
        const auto cells = q.m.cells(6);
        if (any([&](const auto& o) { return touches(o, kBoxB, cells); })) ++by[1];
        else if (touches(drive(q.s, v, w, 0.02, 0.5), kHullB, road) || touches(drive(q.s, v, w, 0.02, 0.5, how[1]), kHullB, road)) ++by[2];
        // people within the 8 mm that are added for the turns between those looked at, or who come to it in the 0.05 s after it stands
        else if (Body more{kBoxB.f + 0.009, kBoxB.r + 0.009, kBoxB.s + 0.009}; any([&](auto o) { for (int k = 1; k <= 6; ++k) { o.push_back(o.back()); o.back().t += 0.01; } return meets(o, more, q.s.people, true); })) ++by[5];
        else { ++by[close ? 3 : 4]; if (std::getenv("SHOW")) std::printf("  seed %u: %s, reason %d at %.3f %.3f, v %.2f w %.2f -> %.2f %.2f, %zu people\n", g_seed + unsigned(i), close ? "near" : "nothing", int(c.reason), c.x, c.y, q.s.v, q.s.w, v, w, q.s.people.size()); }
    }
    const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    std::printf("  %d worlds in %.1f s: %d passed, %d refused; %d began too near. %.1f us a look\n", g_worlds, s, passed, refused, near, us / double(calls));
    std::printf("  refused: %d it does touch what was drawn; %d only the cells (0.10 m) it lies in; %d only with half the braking; %d only the 8 mm and 0.05 s more for people; %d began too near; %d for nothing\n", by[0], by[1], by[2], by[5], by[3], by[4]);
    CHECK_EQ(bad, 0); CHECK_EQ(worse, 0); CHECK_EQ(no_reason, 0);
    CHECK(by[4] * 150 <= g_worlds);                                       // tight: 0.4 % in 440 000 worlds, nearly all of them people who reach a standing chair within hundredths of a second, too
    CHECK(passed > g_worlds / 10);
}

int main(int argc, char** argv) {
    if (argc > 1) g_worlds = std::atoi(argv[1]);
    if (argc > 2) g_seed = unsigned(std::atoi(argv[2]));
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    for (auto& c : check::cases()) { const int b = check::failures(); c.fn(); std::printf("%s %s\n", check::failures() == b ? "ok  " : "FAIL", c.name); }
    std::printf("%zu tests, %d failures\n", check::cases().size(), check::failures());
    return check::failures() ? 1 : 0;
}
