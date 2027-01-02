#include "planner/room.hh"

#include <algorithm>
#include <cmath>

namespace planner {
namespace num = chair::num;

// Metres from every cell to the border of the nearest blocked one (P. Felzenszwalb, D. Huttenlocher, "Distance transforms of
// sampled functions", 2012, written from its text): exact, two passes.
void Room::far(const uint8_t* block, float* out) {
    constexpr float kNone = 1e6f;
    for (int iy = 0; iy < ny_; ++iy) {          // along x: cells to the nearest in the row, squared
        float d = kNone;
        for (int ix = 0; ix < nx_; ++ix) { const int i = iy * nx_ + ix; d = block[i] ? 0.0f : d + 1.0f; work_[i] = d; }
        d = kNone;
        for (int ix = nx_ - 1; ix >= 0; --ix) { const int i = iy * nx_ + ix; d = block[i] ? 0.0f : d + 1.0f; const float m = std::min(work_[i], d); work_[i] = m * m; }
    }
    int v[kSide]; float z[kSide + 1];
    for (int ix = 0; ix < nx_; ++ix) {
        const auto f = [&](int q) { return work_[size_t(q) * nx_ + ix]; };
        int k = 0; v[0] = 0; z[0] = -1e18f; z[1] = 1e18f;
        for (int q = 1; q < ny_; ++q) {
            float s;
            while (true) {
                const int p = v[k];
                s = ((f(q) - f(p)) + float(q * q - p * p)) / float(2 * (q - p));
                if (s > z[k] || k == 0) break;
                --k;
            }
            if (s <= z[k]) { v[k] = q; continue; }              // k == 0 and the first one is never the nearest
            ++k; v[k] = q; z[k] = s; z[k + 1] = 1e18f;
        }
        k = 0;
        for (int q = 0; q < ny_; ++q) {
            while (z[k + 1] < float(q)) ++k;
            const int p = v[k];
            out[size_t(q) * nx_ + ix] = std::min(9.0f, float(res_) * (std::sqrt(float((q - p) * (q - p)) + f(p)) - 0.5f));
        }
    }
}

bool Room::take(const chair::MapView& m, const chair::Pose2& now, const Body* body, int bodies, uint32_t uses) {
    nx_ = ny_ = 0;
    if (!m.valid() || !std::isfinite(m.pose.x) || !std::isfinite(m.pose.y) || !std::isfinite(m.pose.heading) || !std::isfinite(m.x0) ||
        !std::isfinite(m.y0) || !(m.res >= 0.02f) || m.res > 0.5f || m.nx > 4096 || m.ny > 4096)
        return false;
    pose_ = m.pose; res_ = m.res; c_ = std::cos(pose_.heading); s_ = std::sin(pose_.heading);
    const double mid = (num::hull_front - num::hull_rear) / 2;
    const chair::Pose2 in = chair::compose(chair::inverse(pose_), now);      // the chair in the map's base_link
    const double cx = (in.x + mid * std::cos(in.heading) - m.x0) / m.res, cy = (in.y + mid * std::sin(in.heading) - m.y0) / m.res;
    if (!(cx >= 0 && cy >= 0 && cx < m.nx && cy < m.ny)) return false;      // the chair is not on it
    const int half = std::min(kSide / 2, int(std::ceil(kReach / res_)));
    const int i0 = std::max(0, int(cx) - half), i1 = std::min(int(m.nx), int(cx) + half);
    const int j0 = std::max(0, int(cy) - half), j1 = std::min(int(m.ny), int(cy) + half);
    nx_ = i1 - i0; ny_ = j1 - j0; x0_ = m.x0 + i0 * res_; y0_ = m.y0 + j0 * res_;

    const double co = std::cos(in.heading), si = std::sin(in.heading), more = 0.05 + res_ / 2;
    const double close2 = kClose * kClose, mx = in.x + mid * co, my = in.y + mid * si;
    for (int j = 0; j < ny_; ++j)
        for (int i = 0; i < nx_; ++i) {
            const size_t at = size_t(j) * nx_ + i, from = size_t(j + j0) * m.nx + i + i0;
            const auto cls = chair::Cls(m.cls[from]);
            const uint8_t use = m.use[from], age = m.age[from];
            bool thing = false, edge = false, unseen = false;
            const double bx = x0_ + i * res_, by = y0_ + j * res_;
            age_[at] = age;
            if (age == 255) unseen = true;
            else switch (cls) {
                case chair::Cls::floor: case chair::Cls::ramp:
                    if (use == 0) unseen = true;                // ground of unknown use
                    else edge = use > 31 || !(uses >> use & 1u);
                    break;
                case chair::Cls::kerb: case chair::Cls::stairs_or_drop: edge = true; break;
                case chair::Cls::person: case chair::Cls::vehicle: case chair::Cls::mobility: {
                    const double ox = pose_.x + c_ * bx - s_ * by, oy = pose_.y + s_ * bx + c_ * by;
                    thing = true;
                    for (int b = 0; b < bodies && thing; ++b) thing = std::hypot(ox - body[b].x, oy - body[b].y) > body[b].r + 0.5;
                    break;
                }
                case chair::Cls::wall: case chair::Cls::door: case chair::Cls::glass: case chair::Cls::furniture:
                case chair::Cls::vegetation: case chair::Cls::other_obstacle: thing = true; break;
                default: unseen = true;                         // unknown, or a number that is no class
            }
            const double a = (bx - in.x) * co + (by - in.y) * si, b = -(bx - in.x) * si + (by - in.y) * co;
            if (unseen && a > -num::hull_rear - more && a < num::hull_front + more && std::abs(b) < num::hull_side + more) unseen = false;      // it stands there
            is_thing_[at] = thing; is_unseen_[at] = unseen; is_edge_[at] = edge || unseen;
            is_close_[at] = edge || (unseen && (bx - mx) * (bx - mx) + (by - my) * (by - my) < close2);
        }
    far(is_thing_.data(), thing_.data());
    far(is_close_.data(), known_.data());
    far(is_edge_.data(), edge_.data());
    const float off = float(num::road_stop - num::thing_stop), later = float(kLater);
    for (int i = 0; i < nx_ * ny_; ++i) {
        known_[i] = std::min(thing_[i], known_[i] - off);
        soft_[i] = std::min(known_[i], edge_[i] + later - off);
    }
    return true;
}

template <class T> double Room::ask(const T& map, double u, double v, double outside) const {
    const int i = int(std::floor(u)), j = int(std::floor(v));
    if (!(u >= 0 && v >= 0) || i + 1 >= nx_ || j + 1 >= ny_) return outside;
    const double a = u - i, b = v - j;
    const float* r = map.data() + size_t(j) * nx_ + i;
    return (1 - b) * ((1 - a) * r[0] + a * r[1]) + b * ((1 - a) * r[nx_] + a * r[nx_ + 1]);
}

void Room::row(double x, double y, double dx, double dy, int n, double* out) const {
    double u, v;
    cells(x, y, u, v);
    const double du = (c_ * dx + s_ * dy) / res_, dv = (-s_ * dx + c_ * dy) / res_;
    const double off = 0.3;                     // beyond the map's end: as unseen ground
    for (int i = 0; i < n; ++i) out[i] = ask(soft_, u + i * du, v + i * dv, off);
}

Room::Least Room::at(double x, double y) const {
    double u, v;
    cells(x, y, u, v);
    return {ask(edge_, u, v, -1.0), ask(thing_, u, v, -1.0)};
}

double Room::known(double x, double y) const { double u, v; cells(x, y, u, v); return ask(known_, u, v, -1.0); }
bool Room::seen(double x, double y) const {
    double u, v;
    cells(x, y, u, v);
    const int i = int(std::floor(u + 0.5)), j = int(std::floor(v + 0.5));
    return i >= 0 && j >= 0 && i < nx_ && j < ny_ && !is_unseen_[size_t(j) * nx_ + i];
}

double Room::slope(double x, double y, double& gx, double& gy) const {
    double u, v;
    cells(x, y, u, v);
    const auto f = [&](double a, double b) { return std::min(ask(edge_, a, b, -1.0) - need_edge, ask(thing_, a, b, -1.0)); };
    const double h = 0.6, a = f(u + h, v) - f(u - h, v), b = f(u, v + h) - f(u, v - h), n = std::hypot(a, b);
    gx = gy = 0;
    if (n > 1e-6) { gx = (c_ * a - s_ * b) / n; gy = (s_ * a + c_ * b) / n; }
    return f(u, v);
}

Room::Least Room::hull(const chair::Pose2& p) const {
    const double c = std::cos(p.heading), s = std::sin(p.heading), mid = (num::hull_front - num::hull_rear) / 2, half = (num::hull_front + num::hull_rear) / 2;
    Least least = at(p.x + mid * c, p.y + mid * s);
    const double round = std::hypot(half, num::hull_side);
    least.edge -= round; least.thing -= round;
    if (least.edge > num::road_slow && least.thing > num::thing_slow) return least;             // far from everything
    least = {9.0, 9.0};
    const auto side = [&](double a0, double b0, double a1, double b1, int n) {
        for (int i = 0; i < n; ++i) {
            const double t = double(i) / n, a = a0 + t * (a1 - a0), b = b0 + t * (b1 - b0);
            const Least q = at(p.x + a * c - b * s, p.y + a * s + b * c);
            least.edge = std::min(least.edge, q.edge); least.thing = std::min(least.thing, q.thing);
        }
    };
    const double f = num::hull_front, r = -num::hull_rear, w = num::hull_side;
    side(f, w, r, w, 14); side(r, w, r, -w, 9); side(r, -w, f, -w, 14); side(f, -w, f, w, 9);
    const double near = std::min(least.edge, least.thing);
    if (near < 0.3) {
        // the circle round a swivel is cut at the driving box's side: what is left of it as three smaller ones, whose joints the spare covers
        constexpr double more = num::park_room + kMore, round = num::caster_swing + more, side_ = num::box_side + kMore;
        struct Disc { double x, y, r; };
        constexpr double in = side_ - num::caster_y;            // from the swivel to the cut
        static_assert(in < round, "else nothing is cut");
        constexpr Disc discs[] = {{num::caster_x, num::caster_y, in}, {num::caster_x + 0.10, side_ - 0.14, 0.14}, {num::caster_x - 0.10, side_ - 0.14, 0.14}};
        constexpr double used = kMore - kStill;
        least.slim = near >= more; least.still_slim = near >= more - used;
        for (const Disc& d : discs)
            for (double y : {d.y, -d.y}) {
                const Least q = at(p.x + d.x * c - y * s, p.y + d.x * s + y * c);
                least.slim = least.slim && std::min(q.edge, q.thing) >= d.r;
                least.still_slim = least.still_slim && std::min(q.edge, q.thing) >= d.r - used;
            }
        const double F = num::box_front, R = -num::box_rear, W = num::box_side;
        least.clear = least.still_clear = near >= std::max({F - f, r - R, W - w}) - kMore;           // what is between the two outlines is nearer than that to the one, or than kMore to the other
        if (least.clear && near < std::hypot(F - f, W - w) + kMore) {
            const Least with = least;
            least = {9.0, 9.0};
            side(F, W, R, W, 12); side(R, W, R, -W, 9); side(R, -W, F, -W, 12); side(F, -W, F, W, 9);
            const double boxed = std::min(least.edge, least.thing);
            least = with; least.clear = boxed >= kMore; least.still_clear = boxed >= kStill;
        }
    }
    return least;
}

double Room::age(const chair::Pose2& p, int dir, double part) const {
    const double c = std::cos(p.heading), s = std::sin(p.heading);
    std::array<uint8_t, 128> got{};
    size_t n = 0;
    for (double a = 0.5; a < 2.01; a += 0.25)
        for (double b = -0.5; b < 0.51; b += 0.25) {
            const double q = dir > 0 ? num::hull_front + a : -num::hull_rear - a;
            double u, v;
            cells(p.x + q * c - b * s, p.y + q * s + b * c, u, v);
            const int i = int(std::floor(u + 0.5)), j = int(std::floor(v + 0.5));
            got[n++] = i >= 0 && j >= 0 && i < nx_ && j < ny_ ? age_[size_t(j) * nx_ + i] : 255;
        }
    const size_t k = std::min(n - 1, size_t(part * n));
    std::nth_element(got.begin(), got.begin() + k, got.begin() + n);
    return got[k] == 255 ? 1e9 : 0.05 * got[k];
}

}  // namespace planner
