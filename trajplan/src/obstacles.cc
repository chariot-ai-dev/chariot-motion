// Obstacles on the reference path (trajplan.hh).
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "trajplan/trajplan.hh"

namespace trajplan {

namespace {

struct Box { double cx, cy, h, hx, hy; };

// Separating axis test of two oriented rectangles.
bool overlap(const Box& a, const Box& b) {
    const double ax[2][2] = {{std::cos(a.h), std::sin(a.h)}, {-std::sin(a.h), std::cos(a.h)}};
    const double bx[2][2] = {{std::cos(b.h), std::sin(b.h)}, {-std::sin(b.h), std::cos(b.h)}};
    const double dx = b.cx - a.cx, dy = b.cy - a.cy;
    const double* axes[4] = {ax[0], ax[1], bx[0], bx[1]};
    for (const double* u : axes) {
        const double ra = a.hx * std::fabs(ax[0][0] * u[0] + ax[0][1] * u[1]) +
                          a.hy * std::fabs(ax[1][0] * u[0] + ax[1][1] * u[1]);
        const double rb = b.hx * std::fabs(bx[0][0] * u[0] + bx[0][1] * u[1]) +
                          b.hy * std::fabs(bx[1][0] * u[0] + bx[1][1] * u[1]);
        if (std::fabs(dx * u[0] + dy * u[1]) > ra + rb) return false;
    }
    return true;
}

}  // namespace

std::vector<Obstacle> boundary_obstacles(const std::vector<double>& xs, const std::vector<double>& ys,
                                         uint32_t id_base, double stamp, double half_w) {
    std::vector<Obstacle> out;
    const size_t n = std::min(xs.size(), ys.size());
    for (size_t k = 0; k + 1 < n; ++k) {
        const double dx = xs[k + 1] - xs[k], dy = ys[k + 1] - ys[k];
        const double len = std::hypot(dx, dy);
        if (len < 0.05) continue;
        Obstacle o;
        o.id = id_base + static_cast<uint32_t>(k);
        o.x = 0.5 * (xs[k] + xs[k + 1]);
        o.y = 0.5 * (ys[k] + ys[k + 1]);
        o.yaw = std::atan2(dy, dx);
        o.half_x = 0.5 * len;
        o.half_y = half_w;
        o.stamp = stamp;
        o.is_static = true;
        o.cls = 13;                       // OTHER_OBSTACLE
        out.push_back(o);
    }
    return out;
}

bool grid_limit(const Reference& ref, const std::vector<GridCell>& cells, const ObstacleParams& op,
                PathObstacle* out, uint32_t id, std::vector<GridCell>* hit) {
    const size_t m = ref.pts.size();
    if (m < 1 || cells.empty()) return false;
    // the footprint: rear axle at the point, ego_front ahead, ego_rear behind (path_obstacles' box)
    const double fl = 0.5 * (op.ego_front + op.ego_rear), fo = 0.5 * (op.ego_front - op.ego_rear);
    const double hw = op.ego_half_width + op.lat_margin;
    const auto& r0 = ref.pts[0];
    const double c0 = std::cos(r0.heading), s0 = std::sin(r0.heading);
    const double ex = r0.x + fo * c0, ey = r0.y + fo * s0;
    // the cells in range and not under the ego as it stands (the ego cannot stand on an obstacle)
    const bool body = op.body_front >= 0 && op.body_rear >= 0 && op.body_half_width >= 0;
    std::vector<GridCell> near;
    for (const auto& g : cells) {
        const double dx = g.x - r0.x, dy = g.y - r0.y;
        if (dx * dx + dy * dy > op.grid_range * op.grid_range) continue;
        if (body) {
            // from the rear axle; the whole cell must be inside
            const double bx = dx * c0 + dy * s0, by = -dx * s0 + dy * c0, h = op.grid_cell_half;
            if (bx + h <= op.body_front && bx - h >= -op.body_rear && std::fabs(by) + h <= op.body_half_width) continue;
        } else {
            const double lx = (g.x - ex) * c0 + (g.y - ey) * s0, ly = -(g.x - ex) * s0 + (g.y - ey) * c0;
            if (std::fabs(lx) <= fl && std::fabs(ly) <= op.ego_half_width) continue;
        }
        near.push_back(g);
    }
    if (static_cast<int>(near.size()) < op.grid_min_cells) return false;
    const double reach2 = std::pow(fl + hw + 2 * op.grid_cell_half + 0.5, 2);
    for (size_t i = 0; i < m; ++i) {
        const auto& r = ref.pts[i];
        if (r.s - op.ego_front > op.grid_range) break;
        const double c = std::cos(r.heading), sn = std::sin(r.heading);
        const double bx = r.x + fo * c, by = r.y + fo * sn;
        int n = 0;
        double lx_min = 1e18;                   // the nearest hit cell, along the footprint's axis from its centre
        for (const auto& g : near) {
            const double dx = g.x - bx, dy = g.y - by;
            if (dx * dx + dy * dy > reach2) continue;
            const double lx = dx * c + dy * sn;
            // a cell is an AREA: it counts when it overlaps the footprint (a cell touching the bumper is a hit)
            if (std::fabs(lx) <= fl + op.grid_cell_half && std::fabs(-dx * sn + dy * c) <= hw + op.grid_cell_half) {
                ++n;
                lx_min = std::min(lx_min, lx);
                if (hit) hit->push_back(g);
            }
        }
        if (n < op.grid_min_cells && hit) hit->clear();
        if (n >= op.grid_min_cells) {
            // the obstacle's near face along the path, from the rear axle at the start: the point's s + the cell's
            // offset from the rear axle (fo + lx) - half a cell; never negative: a hit is a stop, however near
            const double s_rear = std::max(0.0, r.s + fo + lx_min - op.grid_cell_half);
            *out = {id, s_rear, 0.0, 0.0, op.time_gap, op.min_gap, false, PathObstacle::STATIC};
            return true;
        }
    }
    return false;
}

int apply_caution(Reference& ref, const std::vector<Obstacle>& obs, double t, const ObstacleParams& op) {
    int n = 0;
    const size_t m = ref.pts.size();
    if (m < 3 || op.caution_v <= 0) return 0;
    for (const auto& o : obs) {
        if (o.is_static || std::max(o.half_x, o.half_y) > op.caution_size) continue;
        if (std::hypot(o.vx, o.vy) > 0.5) continue;              // a MOVING one: the crossing rule's
        const double dt = std::max(0.0, t - o.stamp);
        const double ox = o.x + o.vx * dt, oy = o.y + o.vy * dt;
        size_t best = 0;
        double bd = 1e18;
        for (size_t i = 0; i < m; ++i) {
            const double d2 = (ref.pts[i].x - ox) * (ref.pts[i].x - ox) + (ref.pts[i].y - oy) * (ref.pts[i].y - oy);
            if (d2 < bd) { bd = d2; best = i; }
        }
        if (best == 0 || best + 1 >= m) continue;                // beside / behind the ego, or past the path
        const auto& r = ref.pts[best];
        const double d = -(ox - r.x) * std::sin(r.heading) + (oy - r.y) * std::cos(r.heading);
        const double band = std::max(o.half_x, o.half_y) + op.ego_half_width + op.lat_margin;
        if (std::fabs(d) > band + op.caution_lat) continue;      // far from the edge
        if (r.s < op.ego_front * 0.5) continue;
        for (auto& q : ref.pts)
            // the rear axle's s while the FRONT bumper is within 4 m before / 3 m past it
            if (q.s >= r.s - op.ego_front - 4.0 && q.s <= r.s + 3.0) q.v_limit = std::min(q.v_limit, op.caution_v);
        ++n;
    }
    return n;
}

std::vector<PathObstacle> path_obstacles(const Reference& ref, const std::vector<Obstacle>& obs,
                                         double t, const ObstacleParams& op, int* inconsistent, double ego_v) {
    std::vector<PathObstacle> out;
    const size_t m = ref.pts.size();
    if (m < 2) return out;
    // the ego's footprint along the path (rear axle at the point; rear overhang
    // 1.0 m, front ego_front; half width + margin), every ~1 m
    const double rear_oh = op.ego_rear;
    const double fl = 0.5 * (op.ego_front + rear_oh), fo = 0.5 * (op.ego_front - rear_oh);
    for (const auto& o : obs) {
        if (o.is_static) {
            // a static object: the EXACT corridor test (its oriented box
            // against the ego's footprint swept along the path; a big or
            // rotated box is not approximated by its centre)
            // ... unless a mover (truth) already covers it: the mover is the
            // object (a vehicle's cells seen again as a static object)
            bool dup = false;
            for (const auto& m : obs)
                if (!m.is_static &&
                    overlap(Box{m.x, m.y, m.yaw, m.half_x + 0.5, m.half_y + 0.5},
                            Box{o.x, o.y, o.yaw, o.half_x, o.half_y})) {
                    dup = true;
                    break;
                }
            if (dup) continue;
            // only within static_range of the ego (the path's start): spr's
            // static boxes are trusted there (a phantom bar seen in tests)
            if (std::hypot(o.x - ref.pts[0].x, o.y - ref.pts[0].y) - std::hypot(o.half_x, o.half_y) >
                op.static_range)
                continue;
            const Box ob{o.x, o.y, o.yaw, o.half_x, o.half_y};
            // CONSISTENCY: a static object over the ego's own footprint (no
            // margin) cannot be: the ego stands there. Dropped and counted
            // (spr's oversized hull boxes, step 2): never planned around.
            {
                const auto& r0 = ref.pts[0];
                const Box ego0{r0.x + fo * std::cos(r0.heading), r0.y + fo * std::sin(r0.heading), r0.heading,
                               fl, op.ego_half_width};
                if (overlap(ego0, ob)) {
                    if (inconsistent) ++*inconsistent;
                    continue;
                }
            }
            const double reach2 = std::pow(std::hypot(o.half_x, o.half_y) + fl + op.ego_half_width + 1.0, 2);
            for (size_t i = 0; i < m; i += 2) {
                const auto& r = ref.pts[i];
                if ((r.x - o.x) * (r.x - o.x) + (r.y - o.y) * (r.y - o.y) > reach2) continue;
                const Box eb{r.x + fo * std::cos(r.heading), r.y + fo * std::sin(r.heading), r.heading, fl,
                             op.ego_half_width + op.lat_margin};
                if (overlap(eb, ob)) {
                    // the front bumper touches it when the rear axle is at r.s
                    const double s_rear = r.s + op.ego_front - 1.0;
                    if (s_rear >= op.ego_front * 0.5)
                        out.push_back({o.id, s_rear, 0.0, 0.0, op.time_gap, op.min_gap, false, PathObstacle::STATIC});
                    break;
                }
            }
            continue;
        }
        // predicted to the plan's start (constant velocity; statics stay)
        const double dt = o.is_static ? 0.0 : std::max(0.0, t - o.stamp);
        const double ox = o.x + o.vx * dt, oy = o.y + o.vy * dt;
        // nearest reference point (the path is 0.5 m apart: a scan is cheap)
        size_t best = 0;
        double bd = 1e18;
        for (size_t i = 0; i < m; ++i) {
            const double d2 = (ref.pts[i].x - ox) * (ref.pts[i].x - ox) +
                              (ref.pts[i].y - oy) * (ref.pts[i].y - oy);
            if (d2 < bd) {
                bd = d2;
                best = i;
            }
        }
        const auto& r = ref.pts[best];
        const double ch = std::cos(r.heading), sh = std::sin(r.heading);
        const double lon = (ox - r.x) * ch + (oy - r.y) * sh;
        const double d = -(ox - r.x) * sh + (oy - r.y) * ch;
        const double s_c = r.s + lon;
        if (s_c < -1.0 || s_c > ref.length() + 5.0) continue;   // behind or beyond the path
        const double rel = wrap_pi(o.yaw - r.heading);
        const double half_lat = o.half_x * std::fabs(std::sin(rel)) + o.half_y * std::fabs(std::cos(rel));
        const double half_lon = o.half_x * std::fabs(std::cos(rel)) + o.half_y * std::fabs(std::sin(rel));
        const double reach = half_lat + op.ego_half_width + op.lat_margin;
        const double v_lat = o.is_static ? 0.0 : -o.vx * sh + o.vy * ch;   // + left
        if (std::fabs(d) > reach) {
            // not in the path NOW: a mover walking / driving ACROSS it (lateral
            // speed > 0.3 m/s) that enters it within the horizon is a stop
            // before its crossing point (until it has crossed: then it is
            // out of the path again and the plan goes on)
            if (ego_v < 0) {   // (candidates of a change: the plain crossing rule)
                if (std::fabs(v_lat) < 0.3 || d * v_lat > 0) continue;            // moving away / along
                const double t_in = (std::fabs(d) - reach) / std::fabs(v_lat);
                if (t_in > op.cross_horizon) continue;
                const double s_rear = s_c - half_lon - op.cross_margin;
                if (s_rear < op.ego_front * 0.5) continue;
                out.push_back({o.id, s_rear, 0.0, d, 0.0, op.min_gap, false, PathObstacle::CROSSING});
                continue;
            }
            // GAP ACCEPTANCE (G2: 3 s after the ego, ignore > 10 s), on the
            // ego's FOOTPRINT swept along the path (a turning ego's front corners
            // reach a crossing lane long before its rear axle): the mover's way is
            // its box swept along its velocity for gap_ignore s; the ego's rear
            // axle s range [s_first, s_last] whose footprint touches that way.
            const double vm = std::hypot(o.vx, o.vy);
            if (o.is_static || vm < 0.3) continue;
            const double hv = std::atan2(o.vy, o.vx);
            const double run = vm * op.gap_ignore;
            const Box way{ox + 0.5 * run * std::cos(hv), oy + 0.5 * run * std::sin(hv), hv,
                          o.half_x + 0.5 * run, o.half_y + 0.3};
            double s_first = -1, s_last = -1;
            size_t i_first = 0;
            for (size_t i = 0; i < m; i += 2) {
                const auto& r = ref.pts[i];
                const Box eb{r.x + fo * std::cos(r.heading), r.y + fo * std::sin(r.heading), r.heading, fl,
                             op.ego_half_width + op.lat_margin};
                if (overlap(eb, way)) {
                    if (s_first < 0) { s_first = r.s; i_first = i; }
                    s_last = r.s;
                } else if (s_first >= 0) {
                    break;
                }
            }
            if (s_first < 0) continue;                                      // its way misses the path
            // the mover's window there: its along-way distance to the touched stretch
            const double cv = std::cos(hv), sv = std::sin(hv);
            double u_min = 1e18, u_max = -1e18;
            for (size_t i = i_first; i < m && ref.pts[i].s <= s_last + 1e-9; i += 2) {
                const auto& r = ref.pts[i];
                const double ex = r.x + fo * std::cos(r.heading), ey = r.y + fo * std::sin(r.heading);
                const double u = (ex - ox) * cv + (ey - oy) * sv;
                u_min = std::min(u_min, u);
                u_max = std::max(u_max, u);
            }
            const double reach_u = std::hypot(fl, op.ego_half_width) + o.half_x;
            const double t_in = (u_min - reach_u) / vm, t_out = (u_max + reach_u) / vm;
            if (t_out < 0 || t_in > op.gap_ignore) continue;               // past it / too far: ignored
            // the ego's timing: from ego_v at ego_accel up to the limit there
            const double vlim = std::max(1.0, ref.at(s_first).v_limit);
            const double v0 = std::min(ego_v, vlim), ea = op.ego_accel;
            auto t_at = [&](double sx) {                                    // rear axle reaches s = sx
                if (sx <= 0) return 0.0;
                const double s_acc = (vlim * vlim - v0 * v0) / (2 * ea);
                if (sx <= s_acc) return (-v0 + std::sqrt(v0 * v0 + 2 * ea * sx)) / ea;
                return (vlim - v0) / ea + (sx - s_acc) / vlim;
            };
            auto s_at = [&](double tt) {
                const double ta = (vlim - v0) / ea;
                if (tt <= ta) return v0 * tt + 0.5 * ea * tt * tt;
                return v0 * ta + 0.5 * ea * ta * ta + vlim * (tt - ta);
            };
            const double rel = std::fabs(wrap_pi(hv - ref.at(s_first).heading));
            bool yield;
            if (rel < 0.35) {
                // a MERGE (it goes the ego's way there): when it reaches the merge,
                // the ego's rear must be ahead of its front by gap_after s of its
                // speed; one already AHEAD of the ego there is a lead (the IDM's)
                const double t_merge = std::max(0.0, t_in);
                const double ego_rear = s_at(t_merge) - 1.0;
                if (u_min - reach_u < 0 && s_first > op.ego_front) continue;   // it is ahead already
                yield = !(ego_rear - s_first - o.half_x >= op.gap_after * vm);
            } else {
                const double t_e = t_at(s_first), t_c = t_at(s_last + 1.0);
                yield = !(t_in >= t_c + op.gap_after || t_out + op.gap_before <= t_e);
            }
            if (std::getenv("G2_DEBUG"))
                std::fprintf(stderr, "g2 t %.1f id %u s %.1f-%.1f t_in %.1f t_out %.1f rel %.2f v %.1f yield %d\n", t,
                             o.id, s_first, s_last, t_in, t_out, rel, ego_v, yield);
            if (!yield) continue;
            // stop the REAR AXLE before s_first (the front bumper s_first + F; a hard
            // stop 1 m short of s_rear): PathObstacle s_rear = s_first + F - 0.5
            // already touching its way: at a MERGE hold where it is (never roll on
            // into the flow); a CROSSING mover with the ego already in its way: go
            // on and clear it (holding there only waits to be hit from the side)
            if (s_first < 0.5 && rel >= 0.35) continue;
            const double s_rear = std::max(s_first, 0.0) + op.ego_front - 0.5;
            out.push_back({o.id, s_rear, 0.0, d, 0.0, op.stop_line_gap, false, PathObstacle::CROSSING});
            continue;
        }
        const double s_rear = s_c - half_lon;
        if (s_rear < op.ego_front * 0.5) continue;   // beside or behind the ego: not a lead
        double v = o.is_static ? 0.0 : o.vx * ch + o.vy * sh;
        if (std::fabs(v_lat) >= 0.3) v = 0.0;        // crossing inside the path: stopped for us
        v = std::max(0.0, v);                         // oncoming in the lane: treat as stopped
        out.push_back({o.id, s_rear, v, d, op.time_gap, op.min_gap, false, PathObstacle::LEAD});
    }
    std::sort(out.begin(), out.end(), [](const PathObstacle& a, const PathObstacle& b) {
        return a.s_rear < b.s_rear;
    });
    return out;
}

}  // namespace trajplan
