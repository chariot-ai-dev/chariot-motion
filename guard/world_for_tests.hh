// world_for_tests.hh: drawn worlds for the last check, and a second judge that shares nothing with it: the chair is moved
// in steps of a millisecond and the outline is laid over what was drawn.
#pragma once
#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace drawn {
using namespace chair;
namespace num = chair::num;

struct P { double x, y; };
struct Poly { std::vector<P> p; Cls cls = Cls::wall; Use use = Use::unknown; bool seen = true; };       // convex, counterclockwise
struct Body { double f, r, s; };
constexpr Body kBoxB{num::box_front, num::box_rear, num::box_side}, kHullB{num::hull_front, num::hull_rear, num::hull_side};

inline Poly quad(double cx, double cy, double h, double lx, double ly, Cls c, Use u = Use::unknown, bool seen = true) {
    Poly q; q.cls = c; q.use = u; q.seen = seen;
    for (auto [a, b] : {P{lx, ly}, P{-lx, ly}, P{-lx, -ly}, P{lx, -ly}})
        q.p.push_back({cx + a * std::cos(h) - b * std::sin(h), cy + a * std::sin(h) + b * std::cos(h)});
    return q;
}
inline std::vector<P> outline(const Pose2& a, const Body& b) {
    std::vector<P> o;
    for (auto [x, y] : {P{b.f, b.s}, P{-b.r, b.s}, P{-b.r, -b.s}, P{b.f, -b.s}})
        o.push_back({a.x + x * std::cos(a.heading) - y * std::sin(a.heading), a.y + x * std::sin(a.heading) + y * std::cos(a.heading)});
    return o;
}
// Do two convex polygons overlap? Separating lines along every edge.
inline bool overlap(const std::vector<P>& a, const std::vector<P>& b) {
    for (int k = 0; k < 2; ++k) {
        const auto &m = k ? b : a, &o = k ? a : b;
        for (size_t i = 0; i < m.size(); ++i) {
            const P p = m[i], q = m[(i + 1) % m.size()];
            bool out = true;
            for (const P& c : o) if ((q.x - p.x) * (c.y - p.y) - (q.y - p.y) * (c.x - p.x) >= 0) { out = false; break; }
            if (out) return false;
        }
    }
    return true;
}
inline double to_disc(const Pose2& a, const Body& b, double x, double y) {       // outline to a point, 0 inside
    const double dx = x - a.x, dy = y - a.y, c = std::cos(a.heading), s = std::sin(a.heading);
    const double bx = c * dx + s * dy, by = -s * dx + c * dy;
    return std::hypot(std::max({bx - b.f, -b.r - bx, 0.0}), std::max(std::fabs(by) - b.s, 0.0));
}

struct Sent { double t, v, w; };            // s from now (negative: before), when it left
struct Scene {
    Pose2 chair; double v = 0, w = 0;
    std::vector<Poly> things;
    std::vector<Track> people;              // in odom, at now
    std::vector<Sent> before;
};

constexpr uint32_t kN = 160;
struct Map {
    std::vector<uint8_t> cls, use, age; MapView view;
    Map() : cls(kN * kN), use(kN * kN), age(kN * kN) {}
    // A cell takes what touches it, however little: the worst wins (not seen, thing, road).
    void draw(const Scene& s, const Pose2& at, uint64_t t, uint32_t epoch) {
        std::fill(cls.begin(), cls.end(), uint8_t(Cls::floor)); std::fill(use.begin(), use.end(), uint8_t(Use::sidewalk)); std::fill(age.begin(), age.end(), 1);
        view = MapView{}; view.t_ns = t; view.epoch = epoch; view.pose = at; view.res = 0.1f; view.x0 = view.y0 = -7.95f; view.nx = view.ny = kN;
        view.cls = cls.data(); view.use = use.data(); view.age = age.data();
        const Pose2 in = inverse(at);
        for (const auto& q : s.things) {
            std::vector<P> p; double lx = 1e9, ly = 1e9, hx = -1e9, hy = -1e9;
            for (const P& c : q.p) { const Pose2 m = compose(in, {c.x, c.y, 0}); p.push_back({m.x, m.y}); lx = std::min(lx, m.x); ly = std::min(ly, m.y); hx = std::max(hx, m.x); hy = std::max(hy, m.y); }
            const int x0 = std::max(0, int(std::floor((lx + 8) * 10)) - 1), x1 = std::min(int(kN) - 1, int((hx + 8) * 10) + 1);
            const int y0 = std::max(0, int(std::floor((ly + 8) * 10)) - 1), y1 = std::min(int(kN) - 1, int((hy + 8) * 10) + 1);
            for (int iy = y0; iy <= y1; ++iy) for (int ix = x0; ix <= x1; ++ix) {
                const double cx = double(view.x0) + ix * double(view.res), cy = double(view.y0) + iy * double(view.res), h = double(view.res) / 2;
                if (!overlap(p, {{cx + h, cy + h}, {cx - h, cy + h}, {cx - h, cy - h}, {cx + h, cy - h}})) continue;
                const size_t i = size_t(iy) * kN + size_t(ix);
                if (!q.seen) { age[i] = 255; cls[i] = use[i] = 0; }
                else if (age[i] != 255) { if (q.cls != Cls::floor) cls[i] = uint8_t(q.cls); use[i] = uint8_t(q.use); }
            }
        }
    }
    std::vector<Poly> cells(double r) const {                                     // what is not free, as squares in odom
        std::vector<Poly> o;
        for (uint32_t iy = 0; iy < kN; ++iy) for (uint32_t ix = 0; ix < kN; ++ix) {
            const size_t i = size_t(iy) * kN + ix;
            if (age[i] != 255 && cls[i] == uint8_t(Cls::floor) && use[i] == uint8_t(Use::sidewalk)) continue;
            const double mx = double(view.x0) + ix * double(view.res), my = double(view.y0) + iy * double(view.res);
            if (std::hypot(mx, my) > r) continue;
            const Pose2 m = compose(view.pose, {mx, my, 0});
            o.push_back(quad(m.x, m.y, view.pose.heading, double(view.res) / 2, double(view.res) / 2, Cls(cls[i]), Use(use[i]), age[i] != 255));
        }
        return o;
    }
};

constexpr double kLate = num::brake_delay + 0.02;                        // and the step of who decides
struct Step { double t; Pose2 p; double v, w; };
// The chair as it is assumed to be: a command takes effect brake_delay after it left, speed and turn change at their rates.
// How it turns while it brakes is not known. turn: rad/s2 at which the turn changes; stays: how much of it goes by the wheels
// instead, each of which changes its speed by decel_sure: braking from a bend they keep the turn until the inner one stands.
// tail: s; the last of a stop goes no faster than speed / tail.
struct Turns { double turn = num::turn_accel_max, stays = 0, tail = 0; };
inline std::vector<Step> drive(const Scene& s, double v, double w, double hold, double share, Turns how = {}, double dt = 0.001) {
    std::vector<Step> out; Pose2 p = s.chair; double sv = s.v, sw = s.w;
    const auto go = [&](double a, double b, double up, double down) {
        double most = (std::fabs(b) < std::fabs(a) || a * b < 0 ? down : up) * dt;
        if (a * b < 0) b = 0;
        if (how.tail > 0 && std::fabs(b) < std::fabs(a) && std::fabs(a - b) > 0.005) most = std::min(most, std::fabs(a - b) * dt / how.tail);
        return std::fabs(b - a) <= most ? b : a + (b > a ? most : -most);
    };
    for (double t = 0; t < 12; t += dt) {
        out.push_back({t, p, sv, sw});
        double gv = s.v, gw = s.w;
        for (const Sent& c : s.before) if (c.t + kLate <= t + 1e-9) { gv = c.v; gw = c.w; }
        if (t + 1e-9 >= kLate) { gv = v; gw = w; }
        if (t + 1e-9 >= kLate + hold) { gv = gw = 0; if (sv == 0 && sw == 0) break; }
        double nv = go(sv, gv, num::decel_sure, num::decel_sure * share), nw = go(sw, gw, how.turn, how.turn * share);
        if (how.stays > 0) {
            const double e = num::track / 2, l = go(sv - e * sw, gv - e * gw, num::decel_sure, num::decel_sure * share), r = go(sv + e * sw, gv + e * gw, num::decel_sure, num::decel_sure * share);
            nv += how.stays * ((l + r) / 2 - nv); nw += how.stays * ((r - l) / num::track - nw);
            if (std::fabs(nv) < 1e-7 && std::fabs(nw) < 1e-7) nv = nw = 0;
        }
        const double turn = (sw + nw) / 2 * dt, by = (sv + nv) / 2 * dt;
        p.x += by * std::cos(p.heading + turn / 2); p.y += by * std::sin(p.heading + turn / 2); p.heading += turn; sv = nv; sw = nw;
    }
    return out;
}
// Does the outline touch one of the things on that way?
inline bool touches(const std::vector<Step>& way, const Body& b, const std::vector<Poly>& things) {
    double since = 1e9; const Step* last = nullptr;
    struct Round { double x = 0, y = 0, r = 0; }; std::vector<Round> all;         // a circle round each: who is out of reach is not asked
    for (const auto& q : things) { Round c; for (const P& p : q.p) { c.x += p.x / double(q.p.size()); c.y += p.y / double(q.p.size()); } for (const P& p : q.p) c.r = std::max(c.r, std::hypot(p.x - c.x, p.y - c.y)); all.push_back(c); }
    const double reach = std::hypot(std::max(b.f, b.r), b.s) + 0.01;
    for (const Step& s : way) {
        if (last) since += std::hypot(s.p.x - last->p.x, s.p.y - last->p.y) + 1.06 * std::fabs(s.p.heading - last->p.heading);
        last = &s;
        if (since < 0.001 && &s != &way.back()) continue;                         // a pose per millimetre
        since = 0;
        const auto o = outline(s.p, b);
        for (size_t i = 0; i < things.size(); ++i) { const double dx = all[i].x - s.p.x, dy = all[i].y - s.p.y, r = all[i].r + reach; if (dx * dx + dy * dy <= r * r && overlap(o, things[i].p)) return true; }
    }
    return false;
}
// ... or a person who goes straight on or stops anywhere, at a place a chair that stands where it is now would leave free?
// unsure: he is as much wider as his place and speed are not known.
inline bool meets(const std::vector<Step>& way, const Body& b, const std::vector<Track>& people, bool unsure = false) {
    for (const auto& m : people) {
        double until = 0;
        const double speed = std::hypot(m.vx, m.vy);
        for (const Step& s : way) {
            const double r = double(m.radius) + (unsure ? std::hypot(2 * std::sqrt(double(m.p_xx)), double(m.sigma_v) * s.t) : 0.0);
            if (s.t < until - 1e-9 && &s != &way.back()) continue;
            until = s.t + 0.01;
            const int n = 1 + int(speed * s.t / 0.01);
            for (int i = 0; i <= n; ++i) {
                const double x = m.x + double(m.vx) * s.t * i / n, y = m.y + double(m.vy) * s.t * i / n;
                if (to_disc(s.p, b, x, y) <= r && to_disc(way.front().p, b, x, y) > r) return true;
                if (to_disc(way.front().p, kHullB, x, y) <= 0) break;             // through a standing chair nobody walks
            }
        }
    }
    return false;
}
}  // namespace drawn
