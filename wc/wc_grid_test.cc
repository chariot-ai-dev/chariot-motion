// wc_grid_test: the wheelchair's stop on the grid through trajplan::grid_limit (the planner's, reused).
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "test/check.hh"
#include "wc/wc_core.hh"
#include "wc/wc_grid.hh"

using namespace wc;

namespace {
// the box under test: the file the build names (//wc:safety_limits)
const SafetyLimits& box_() {
    static const SafetyLimits l = [] {
        SafetyLimits x; std::string why; const char* f = std::getenv("SAFETY_LIMITS");
        if (!load_safety_limits(f ? f : "", &x, &why)) { std::printf("no limits: %s\n", why.c_str()); std::exit(2); }
        std::printf("limits: front %.3f rear %.3f side %.3f (%s)\n", x.front, x.rear, x.side, f);
        return x;
    }();
    return l;
}
GridStop grid_stop(nina_control::Trajectory& tr, const std::vector<trajplan::GridCell>& cells, const SafetyLimits& l,
                   const GridParams& p, double v = 0.8) {   // find and cap, from the path's first point
    const StopModel m;
    const nina_control::Pose at{tr.points[0].x, tr.points[0].y, tr.points[0].heading};
    const auto g = wc::grid_stop(tr, at, v, cells, l, p, m);
    if (g.stop) cap_to_stop(tr, g.s_stop, v, p, m);
    return g;
}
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
    const auto g = grid_stop(tr, box(3.0, 3.4, -0.2, 0.2), box_(), p);       // an obstacle 3.0 m ahead of base_link
    CHECK(g.stop);
    CHECK_NEAR(g.s_obstacle, 3.0, 0.01);                            // the near face itself, not 1.0 m off
    CHECK_NEAR(g.s_stop, 3.0 - box_().front - p.min_gap, 0.01);
    CHECK(g.s_stop + box_().front < 3.0);                           // the box ends before the obstacle
    CHECK(v_at_s(tr, g.s_stop + 0.1) < 0.05);                      // standing at the stop
    CHECK(v_at_s(tr, 0.2) > 0.6);                                   // still moving well before it
    for (size_t i = 1; i < tr.points.size(); ++i)                    // the cap decelerates at <= decel
        if (tr.points[i - 1].velocity > 0.05) {
            const double ds = std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
            const double v0 = tr.points[i - 1].velocity, v1 = tr.points[i].velocity;
            if (ds > 1e-6 && v1 < v0) CHECK((v0 * v0 - v1 * v1) / (2 * ds) <= StopModel{}.decel * 1.2);
        }
}

TEST(one_cell_stops_and_off_path_cells_do_not) {
    GridParams p;
    { auto tr = straight(); CHECK(grid_stop(tr, {{3.05, 0.05}}, box_(), p).stop); }                // one cell that persists is a stop (a table leg)
    { auto tr = straight(); CHECK(!grid_stop(tr, box(2.0, 3.0, box_().side + 0.1, 1.2), box_(), p).stop); }   // beside the path
    { auto tr = straight(); CHECK(!grid_stop(tr, box(9.0, 9.5, -0.2, 0.2), box_(), p).stop); }     // beyond the range
    { auto tr = straight(); const double e = box_().side - 0.08;                       // reaches into the box
      CHECK(grid_stop(tr, box(2.0, 3.0, e, 1.0), box_(), p).stop); }
}

TEST(curved_path_stops_on_its_obstacle) {
    TrajGenParams tp; tp.profile = "circle"; tp.radius = 2.0; tp.v_cruise = 0.8; tp.s_stop = 100; tp.accel = 5;
    TrajGen gen(tp); gen.anchor({0, 0, 0});
    for (double s = 0; s < 1.0; s += 0.05) { auto q = gen.path_at(s); gen.advance(q.x, q.y); }
    auto tr = gen.plan(1.0, 1);
    const auto q = gen.path_at(3.0);                                   // an obstacle ON the arc, ~2 m further
    GridParams p;
    const auto g = grid_stop(tr, box(q.x - 0.2, q.x + 0.2, q.y - 0.2, q.y + 0.2), box_(), p);
    CHECK(g.stop); CHECK(g.s_stop < 2.0 - 0.2 - box_().front);   // before it, on the arc too
}

TEST(near_obstacle_stops_now) {
    const auto& l = box_(); GridParams p;
    // nearer than min_gap to the box, at the stop point itself, and at every distance down to inside the box
    for (double d = p.min_gap; d >= -(l.front - l.body_front); d -= 0.05) {
        auto tr = straight();
        const auto g = grid_stop(tr, box(l.front + d, l.front + d + 0.4, -0.2, 0.2), l, p);
        CHECK(g.stop); CHECK(g.s_stop < 0.01);
        for (const auto& pt : tr.points) CHECK(pt.velocity < 0.05);      // below it WcControl stands
    }
}

TEST(an_obstacle_inside_the_box_stands_the_chair_on_every_side) {
    const auto& l = box_(); GridParams p;
    const double yb = 0.5 * (l.side + l.body_side), xr = 0.5 * (l.rear + l.body_rear);
    const std::vector<std::vector<trajplan::GridCell>> sides = {
        {{0.1, yb}, {0.2, yb}, {0.3, yb}}, {{0.1, -yb}, {0.2, -yb}, {0.3, -yb}}, {{-xr, -0.1}, {-xr, 0.0}, {-xr, 0.1}}};
    for (const auto& c : sides) {
        auto tr = straight(); const auto g = grid_stop(tr, c, l, p);
        CHECK(g.stop); CHECK(g.s_stop < 0.01); CHECK(tr.points[5].velocity == 0);
    }
    // outside the box behind and beside: nothing in the way of a straight path
    auto t3 = straight(); CHECK(!grid_stop(t3, box(-l.rear - 1.0, -l.rear - 0.1, -0.2, 0.2), l, p).stop);
    auto t4 = straight(); CHECK(!grid_stop(t4, box(0.8, 1.4, l.side + 0.1, l.side + 0.5), l, p).stop);
}

TEST(limits_are_read_or_refused) {
    SafetyLimits l; std::string why;
    CHECK(!load_safety_limits("no-such-file.json", &l, &why)); CHECK(!l.valid()); CHECK(!why.empty());
    CHECK(!SafetyLimits{}.valid());
    const std::string f = std::string(std::getenv("TEST_TMPDIR") ? std::getenv("TEST_TMPDIR") : ".") + "/l.json";
    auto refused = [&](const char* text) {
        { FILE* o = std::fopen(f.c_str(), "w"); std::fputs(text, o); std::fclose(o); }
        why.clear(); const bool r = !load_safety_limits(f, &l, &why); return r && !l.valid() && !why.empty();
    };
    CHECK(refused("")); CHECK(refused("{}"));
    CHECK(refused(R"({"frame":"base_link","driving":{"front_m":1,"rear_m":1},"margin_m":{"over_outline":{"front":0.1,"rear":0.1,"side":0.1}}})"));
    CHECK(refused(R"({"frame":"front bumper","driving":{"front_m":1,"rear_m":1,"side_m":1},"margin_m":{"over_outline":{"front":0.1,"rear":0.1,"side":0.1}}})"));
    CHECK(refused(R"({"frame":"base_link","driving":{"front_m":950,"rear_m":250,"side_m":450},"margin_m":{"over_outline":{"front":100,"rear":90,"side":130}}})"));
    CHECK(refused(R"({"frame":"base_link","driving":{"front_m":1,"rear_m":1,"side_m":1},"margin_m":{"over_outline":{"front":-0.1,"rear":0.1,"side":0.1}}})"));
    CHECK(refused(R"({"frame":"base_link","driving":{"front_m":"1","rear_m":1,"side_m":1},"margin_m":{"over_outline":{"front":0.1,"rear":0.1,"side":0.1}}})"));
}

TEST(the_sweep_starts_at_the_chair_not_on_the_path) {
    // the chair stands 0.3 m left of its path: an obstacle beside the path, in the way of the chair, is a stop
    GridParams p; const StopModel m; const auto& l = box_(); auto tr = straight();
    const auto leg = box(1.4, 1.5, l.side + 0.1, l.side + 0.2);
    CHECK(!wc::grid_stop(tr, {0, 0, 0}, 0.5, leg, l, p, m).stop);
    CHECK(wc::grid_stop(tr, {0, 0.3, 0}, 0.5, leg, l, p, m).stop);
}

TEST(the_box_is_swept_over_the_stopping_distance_past_the_end_of_the_path) {
    GridParams p; StopModel m; const auto& l = box_();
    auto tr = straight(); for (auto& q : tr.points) q.x *= 0.01;       // a path of 5 cm
    const double reach = l.front + m.distance(0.8);
    CHECK(wc::grid_stop(tr, {0, 0, 0}, 0.8, box(reach - 0.15, reach + 0.3, -0.2, 0.2), l, p, m).stop);
    CHECK(!wc::grid_stop(tr, {0, 0, 0}, 0.0, box(reach - 0.15, reach + 0.3, -0.2, 0.2), l, p, m).stop);
    m.delay_s = 1.5;                                                    // a slower chain reaches further
    CHECK(wc::grid_stop(tr, {0, 0, 0}, 0.8, box(reach + 0.3, reach + 0.6, -0.2, 0.2), l, p, m).stop);
}

TEST(the_speed_leaves_room_for_the_delay_and_for_half_the_braking) {
    const StopModel m; const double gap = 0.6;
    for (double room = 0.05; room < 5; room += 0.05) {
        const double v = m.speed_for(room, gap);
        CHECK(v > 0); CHECK(m.distance(v) <= room + 1e-9);
        CHECK(v * m.delay_s + v * v / (2 * 0.5 * m.decel) <= room + gap + 1e-9);
    }
    CHECK(m.speed_for(0, gap) == 0); CHECK(m.speed_for(-1, gap) == 0);
    auto tr = straight(); cap_to_stop(tr, 0.3, 0.8, {}, m);             // too fast for 0.3 m: zero at once
    for (const auto& q : tr.points) CHECK(q.velocity == 0);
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
