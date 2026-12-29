// wc_grid_test: the wheelchair's stop on the grid through trajplan::grid_limit (the planner's, reused).
#include <cmath>
#include <cstdio>
#include <vector>

#include "test/check.hh"
#include "wc/wc_core.hh"
#include "wc/wc_grid.hh"

using namespace wc;

namespace {
nina_control::Trajectory straight(double len = 8, double v = 0.8) {
    TrajGenParams tp; tp.profile = "straight"; tp.v_cruise = v; tp.s_stop = 100; tp.accel = 5;
    TrajGen g(tp); g.anchor({0, 0, 0});
    for (double x = 0; x < 1.0; x += 0.05) g.advance(x, 0);           // under way: the profile is at cruise
    auto tr = g.plan(1.0, 1);
    // re-anchor the points at the chair (x = 0) for a clean geometry: the path from base_link
    const double x0 = tr.points[0].x;
    for (auto& p : tr.points) p.x -= x0;
    (void)len;
    return tr;
}
std::vector<trajplan::GridCell> box(double x0, double x1, double y0, double y1) {
    std::vector<trajplan::GridCell> c;
    for (double x = x0 + 0.05; x < x1; x += 0.1) for (double y = y0 + 0.05; y < y1; y += 0.1) c.push_back({x, y});
    return c;
}
double v_at_s(const nina_control::Trajectory& tr, double s) {
    double acc = 0;
    for (size_t i = 1; i < tr.points.size(); ++i) {
        acc += std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
        if (acc >= s) return tr.points[i].velocity;
    }
    return tr.points.back().velocity;
}
}  // namespace

TEST(box_ahead_stops_min_gap_before_it) {
    GridParams p; auto tr = straight();
    const double len = std::hypot(tr.points.back().x - tr.points.front().x, 0);
    CHECK(len > 4.0);                                               // 6 s at 0.8 m/s
    const auto g = grid_stop(tr, box(3.0, 3.4, -0.2, 0.2), p);       // an obstacle 3.0 m ahead of base_link
    CHECK(g.stop);
    // the front (0.75 ahead of base_link) touches it with base_link at ~2.25; the stop: 0.6 m before = ~1.65
    CHECK_NEAR(g.s_obstacle, 3.0, 0.15);
    CHECK_NEAR(g.s_stop, 3.0 - p.ego_front - p.min_gap, 0.15);
    CHECK(v_at_s(tr, g.s_stop + 0.1) < 0.05);                      // standing at the stop
    CHECK(v_at_s(tr, 0.2) > 0.6);                                   // still moving well before it
    for (size_t i = 1; i < tr.points.size(); ++i)                    // the cap decelerates at <= decel
        if (tr.points[i - 1].velocity > 0.05) {
            const double ds = std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
            const double v0 = tr.points[i - 1].velocity, v1 = tr.points[i].velocity;
            if (ds > 1e-6 && v1 < v0) CHECK((v0 * v0 - v1 * v1) / (2 * ds) <= p.decel * 1.2);
        }
}

TEST(phantom_and_off_path_cells_do_not_stop) {
    GridParams p;
    { auto tr = straight(); CHECK(!grid_stop(tr, {{3.05, 0.05}}, p).stop); }               // one phantom cell
    { auto tr = straight(); CHECK(!grid_stop(tr, box(2.0, 3.0, p.ego_half_width + p.lat_margin + 0.1, 1.2), p).stop); }   // beside the path
    { auto tr = straight(); CHECK(!grid_stop(tr, box(9.0, 9.5, -0.2, 0.2), p).stop); }     // beyond the range
    { auto tr = straight(); const double e = p.ego_half_width + p.lat_margin - 0.08;          // inside width + margin
      CHECK(grid_stop(tr, box(2.0, 3.0, e, 1.0), p).stop); }
}

TEST(curved_path_stops_on_its_obstacle) {
    TrajGenParams tp; tp.profile = "circle"; tp.radius = 2.0; tp.v_cruise = 0.8; tp.s_stop = 100; tp.accel = 5;
    TrajGen gen(tp); gen.anchor({0, 0, 0});
    for (double s = 0; s < 1.0; s += 0.05) { auto q = gen.path_at(s); gen.advance(q.x, q.y); }
    auto tr = gen.plan(1.0, 1);
    const auto q = gen.path_at(3.0);                                   // an obstacle ON the arc, ~2 m further
    GridParams p;
    const auto g = grid_stop(tr, box(q.x - 0.2, q.x + 0.2, q.y - 0.2, q.y + 0.2), p);
    CHECK(g.stop); CHECK(g.s_stop > 0.3 && g.s_stop < 2.0);
}

TEST(near_obstacle_stops_now) {
    // an obstacle 0.3 m in front of the chair's front: the chair must stand (s_stop 0). grid_limit (566e656) reads
    // hits within ego_front / 2 as clear: the near-zone guard stops it
    GridParams p; auto tr = straight();
    const auto g = grid_stop(tr, box(p.ego_front + 0.3, p.ego_front + 0.7, -0.2, 0.2), p);
    CHECK(g.stop); CHECK(g.s_stop < 0.05);
    for (const auto& pt : tr.points) CHECK(pt.velocity == 0);
    if (g.near_guard) std::printf("  (stopped by the near-zone guard: grid_limit still reads near hits as clear)\n");
    // ... and at the stop point itself (front min_gap before the box): still standing, never released
    auto tr2 = straight();
    const auto g2 = grid_stop(tr2, box(p.ego_front + p.min_gap, p.ego_front + p.min_gap + 0.4, -0.2, 0.2), p);
    CHECK(g2.stop); CHECK(g2.s_stop < 0.15);                            // at its stop point: stands (grid_limit or the guard)
    // a box behind the chair or beside the near zone never triggers the guard
    auto tr3 = straight(); CHECK(!grid_stop(tr3, box(-1.0, -0.3, -0.2, 0.2), p).stop);
    auto tr4 = straight(); CHECK(!grid_stop(tr4, box(0.8, 1.4, 0.6, 1.0), p).stop);
}

TEST(grid_memory_persistence_and_map_frame) {
    GridParams p; GridMemory m(p);
    const EgoSample at0{0, 10.0, 5.0, M_PI / 2};                         // facing north at (10, 5)
    std::vector<std::pair<float, float>> wall;
    for (float y = -0.3f; y <= 0.3f; y += 0.1f) wall.push_back({2.0f, y});   // 2 m ahead in base_link
    m.add_frame(wall, at0);
    CHECK(m.cells().size() == wall.size());                             // 1 of 1 frame (k capped by frames)
    m.add_frame({}, at0);
    CHECK(m.cells().empty());                                           // seen in 1 of 2 frames: k = 2 not reached
    m.add_frame(wall, at0);
    const auto c = m.cells();
    CHECK(c.size() == wall.size());                                     // 2 of 3
    for (const auto& g : c) { CHECK(std::fabs(g.y - 7.0) < 0.11); CHECK(std::fabs(g.x - 10.0) < 0.41); }   // north = +y, base y = map -x
    m.add_frame({{2.0f, 3.0f}}, at0); m.add_frame({}, at0);
    CHECK(m.cells().empty());                                           // a single flicker never persists
    std::vector<std::pair<float, float>> far{{9.0f, 0.0f}};
    m.add_frame(far, at0); m.add_frame(far, at0);
    CHECK(m.cells().empty());                                           // beyond the range
}

TEST(ego_history_interpolates_by_wall_time) {
    EgoHistory h;
    h.add({1000000000ull, 0, 0, 0}); h.add({1100000000ull, 0.1, 0, 0.1});
    EgoSample e;
    CHECK(h.at(1050000000ull, &e)); CHECK_NEAR(e.x, 0.05, 1e-9); CHECK_NEAR(e.heading, 0.05, 1e-9);
    CHECK(!h.at(2000000000ull, &e));                                    // far beyond the last sample: unknown
    CHECK(!h.at(1, &e));
}

CHECK_MAIN()
