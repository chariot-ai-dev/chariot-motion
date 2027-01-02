// The ways of a car that goes ahead and back, from (0, 0, 0) to a pose: J. A. Reeds and L. A. Shepp, "Optimal paths for a car that goes both
// forwards and backwards", Pacific Journal of Mathematics 145 (1990), section 8. All candidates, not only the shortest: that one may hit something.
// Lengths are for the radius 1. Each candidate is driven in thought and kept only if it ends at the pose. Allocates nothing.
#pragma once
#include <array>
#include <cmath>

namespace planner::reeds_shepp {
struct Piece { int turn = 0; double length = 0; };              // turn 1 left, -1 right, 0 straight; length under 0: back. In a bend it is the angle
struct Way { int n = 0; std::array<Piece, 5> p{}; double cost = 0; };
struct Ways { int n = 0; std::array<Way, 64> w{}; };
constexpr double PI = 3.14159265358979323846;
inline double wrap(double a) { return std::remainder(a, 2 * PI); }

inline void move(double& x, double& y, double& h, int turn, double s) {
    if (!turn) { x += s * std::cos(h); y += s * std::sin(h); return; }
    x += turn * (std::sin(h + turn * s) - std::sin(h));
    y -= turn * (std::cos(h + turn * s) - std::cos(h));
    h += turn * s;
}

inline Way formula(int f, double x, double y, double h) {
    const double q = PI / 2;
    const double am = x - std::sin(h), bm = y - 1 + std::cos(h), ap = x + std::sin(h), bp = y - 1 - std::cos(h);
    const double rm = std::hypot(am, bm), rp = std::hypot(ap, bp);
    const auto tau_omega = [&](double u, double v, double& t, double& o) {
        const double d = wrap(u - v), A = std::sin(u) - std::sin(d), B = std::cos(u) - std::cos(d) - 1;
        t = wrap(std::atan2(bp * A - ap * B, ap * A + bp * B) + (2 * (std::cos(d) - std::cos(v) - std::cos(u)) + 3 < 0 ? PI : 0));
        o = wrap(t - u + v - h);
    };
    switch (f) {
        case 0: { const double t = std::atan2(bm, am); return {3, {{{1, t}, {0, rm}, {1, wrap(h - t)}}}}; }          // left, straight, left
        case 1: {                               // left, straight, right
            if (rp < 2) return {};
            const double u = std::sqrt(rp * rp - 4), t = wrap(std::atan2(bp, ap) + std::atan2(2, u));
            return {3, {{{1, t}, {0, u}, {-1, wrap(t - h)}}}};
        }
        case 2: {                               // left, right, left
            if (rm > 4) return {};
            const double u = -2 * std::asin(rm / 4), t = wrap(std::atan2(bm, am) + u / 2 + PI);
            return {3, {{{1, t}, {-1, u}, {1, wrap(h - t + u)}}}};
        }
        case 3: {                               // four bends, the two in the middle against each other
            const double r = (2 + rp) / 4;
            if (r > 1) return {};
            const double u = std::acos(r); double t, v;
            tau_omega(u, -u, t, v);
            return {4, {{{1, t}, {-1, u}, {1, -u}, {-1, v}}}};
        }
        case 4: {                               // the two in the middle the same way
            const double r = (20 - rp * rp) / 16;
            if (r < 0 || r > 1) return {};
            const double u = -std::acos(r); double t, v;
            tau_omega(u, u, t, v);
            return {4, {{{1, t}, {-1, u}, {1, u}, {-1, v}}}};
        }
        case 5: {                               // left, a quarter right, straight, left
            if (rm < 2) return {};
            const double w = std::sqrt(rm * rm - 4), t = wrap(std::atan2(bm, am) + std::atan2(w, -2));
            return {4, {{{1, t}, {-1, -q}, {0, 2 - w}, {1, wrap(h - q - t)}}}};
        }
        case 6: {                               // left, a quarter right, straight, right
            if (rp < 2) return {};
            const double t = std::atan2(ap, -bp);
            return {4, {{{1, t}, {-1, -q}, {0, 2 - rp}, {-1, wrap(t + q - h)}}}};
        }
        default: {                              // left, a quarter right, straight, a quarter left, right
            if (rp < 2) return {};
            const double u = 4 - std::sqrt(rp * rp - 4);
            if (u > 0) return {};
            const double t = wrap(std::atan2((4 - u) * ap - 2 * bp, -2 * ap + (u - 4) * bp));
            return {5, {{{1, t}, {-1, -q}, {0, u}, {1, -q}, {-1, wrap(t - h)}}}};
        }
    }
}

inline void ways(double gx, double gy, double gh, Ways& out) {
    out.n = 0;
    for (int f = 0; f < 8; ++f)
        for (int back : {1, -1}) for (int side : {1, -1}) for (int reversed : {0, 1}) {                 // in a mirror, and from the other end
            double x = gx, y = gy;
            if (reversed) { x = gx * std::cos(gh) + gy * std::sin(gh); y = gx * std::sin(gh) - gy * std::cos(gh); }
            Way w = formula(f, back * x, side * y, back * side * gh);
            if (!w.n) continue;
            for (int i = 0; i < w.n; ++i) { w.p[i].length *= back; w.p[i].turn *= side; }
            if (reversed) for (int i = 0; i < w.n / 2; ++i) std::swap(w.p[i], w.p[w.n - 1 - i]);
            double a = 0, b = 0, c = 0;
            for (int i = 0; i < w.n; ++i) move(a, b, c, w.p[i].turn, w.p[i].length);
            if (std::hypot(a - gx, b - gy) < 1e-6 && std::abs(wrap(c - gh)) < 1e-6 && out.n < 64) out.w[out.n++] = w;
        }
}
}  // namespace planner::reeds_shepp
