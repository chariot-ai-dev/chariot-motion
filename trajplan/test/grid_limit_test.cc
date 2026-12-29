// grid_limit: the perception grid's occupied cells as ONE static limit on the path.
#include <cmath>
#include <cstdio>
#include <vector>

#include "trajplan/trajplan.hh"

using namespace trajplan;

static int fails = 0;
#define EXPECT(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

static Reference straight(double len, double ds = 0.5) {   // along +x from the origin, a point every ds
    Reference r;
    for (double s = 0; s <= len + 1e-9; s += ds) {
        RefPoint p{};
        p.x = s; p.y = 0; p.s = s; p.heading = 0;
        r.pts.push_back(p);
    }
    return r;
}

static std::vector<GridCell> block(double x0, double x1, double y0, double y1, double res = 0.4) {
    std::vector<GridCell> c;
    for (double x = x0; x <= x1 + 1e-9; x += res)
        for (double y = y0; y <= y1 + 1e-9; y += res) c.push_back({x, y});
    return c;
}

int main() {
    const Reference ref = straight(60);
    ObstacleParams op;                       // ego_front 3.8, half width 1.08 + lat margin 0.3, range 35, min 3
    PathObstacle o{};
    // a car-sized block of cells 20 m ahead in the lane -> a stop whose bumper point is at its rear face
    EXPECT(grid_limit(ref, block(20.0, 24.4, -0.8, 0.8), op, &o), "a block in the lane stops");
    EXPECT(o.kind == PathObstacle::STATIC && o.id == 900000 && o.v == 0.0, "static, id 900000");
    // s_rear = the block's near face along the path from the rear axle: cell centres from x = 20.0, half cell 0.2
    EXPECT(std::fabs(o.s_rear - 19.8) < 1e-6, "s_rear %.3f (19.8)", o.s_rear);
    // a single phantom cell, and two, do not stop the car (min 3)
    EXPECT(!grid_limit(ref, {{15.0, 0.0}}, op, &o), "one phantom cell does not stop");
    EXPECT(!grid_limit(ref, {{15.0, 0.0}, {15.4, 0.0}}, op, &o), "two cells do not stop");
    // beside the lane (|y| > half width + margin + 0) -> clear
    EXPECT(!grid_limit(ref, block(20.0, 24.4, 1.8, 3.0), op, &o), "a block beside the path is clear");
    // beyond grid_range -> clear; with a longer range -> a stop
    EXPECT(!grid_limit(ref, block(45.0, 49.0, -0.8, 0.8), op, &o), "beyond range: clear");
    op.grid_range = 60;
    EXPECT(grid_limit(ref, block(45.0, 49.0, -0.8, 0.8), op, &o), "within a longer range: a stop");
    op.grid_range = 35;
    // cells under the ego as it stands (its own body seen by its cameras) are ignored
    EXPECT(!grid_limit(ref, block(-0.6, 3.0, -0.8, 0.8), op, &o), "cells over the ego's footprint are ignored");
    // the nearest block wins
    EXPECT(grid_limit(ref, [] { auto a = block(25, 27, -0.8, 0.8), b = block(10, 12, -0.8, 0.8); a.insert(a.end(), b.begin(), b.end()); return a; }(), op, &o) && o.s_rear < 12.0,
           "the nearer block wins (s_rear %.2f)", o.s_rear);
    // NEAR RANGE (a hit at the bumper read CLEAR and the chair drove into the box in SITL).
    // The car: a block 0.3 m ahead of the front bumper (3.8 m) -> a stop at its face, never clear
    EXPECT(grid_limit(ref, block(3.8 + 0.3 + 0.2, 3.8 + 2.0, -0.8, 0.8), op, &o) &&
           std::fabs(o.s_rear - 4.1) < 1e-6, "car: a block 0.3 m ahead of the bumper stops at 4.10 (s_rear %.3f)", o.s_rear);
    // A chair: front 0.75, rear 0.35, half width 0.35 + margin 0.10, 0.10 m cells, 8 m range,
    // path points every 0.10 m: a box d = 0.1 .. 0.7 m ahead of the bumper is a stop with a gap of d
    {
        ObstacleParams wc;
        wc.ego_front = 0.75; wc.ego_rear = 0.35; wc.ego_half_width = 0.35; wc.lat_margin = 0.10;
        wc.grid_cell_half = 0.05; wc.grid_range = 8.0; wc.min_gap = 0.6;
        const Reference wref = straight(8.0, 0.1);
        for (double d = 0.1; d <= 0.7 + 1e-9; d += 0.1) {
            PathObstacle w{};
            const bool hit = grid_limit(wref, block(0.75 + d + 0.05, 0.75 + d + 0.45, -0.2, 0.2, 0.1), wc, &w);
            const double gap = w.s_rear - wc.ego_front;
            EXPECT(hit && w.kind == PathObstacle::STATIC && std::fabs(gap - d) < 1e-6,
                   "chair: a box %.1f m ahead of the bumper is a stop with gap %.1f (hit %d, gap %.3f)", d, d, hit, gap);
        }
        // touching the bumper (the near face at the front: gap 0) and the path ending right there: still a stop
        PathObstacle w{};
        EXPECT(grid_limit(straight(0.0), block(0.80, 1.2, -0.2, 0.2, 0.1), wc, &w) && w.s_rear >= 0.0 &&
               w.s_rear - wc.ego_front < 0.01, "chair: a box at the bumper on a one-point path is a stop (s_rear %.3f)", w.s_rear);
        // beside the chair's corridor (|y| > 0.45 + half a cell): clear
        EXPECT(!grid_limit(wref, block(1.2, 1.6, 0.55, 0.9, 0.1), wc, &w), "chair: a box beside the corridor is clear");
    }
    std::printf(fails ? "grid_limit_test: %d FAILED\n" : "grid_limit_test: OK\n", fails);
    return fails ? 1 : 0;
}
