#include "planner/motion.hh"

#include <algorithm>
#include <cmath>

namespace planner {
namespace num = chair::num;
namespace {
constexpr double kMid = (num::hull_front - num::hull_rear) / 2;
constexpr double kDt = 0.1;                     // s between the points of a way
constexpr double kAtThing = 0.05;               // m kept to a thing in any case, as the chair stands or leaves: half a cell of the map, so much it may be off
constexpr double kNotNearer = 0.01;             // m: who stands too near already may come so much nearer on the way out, no more
double clip(double a, double lo, double hi) { return std::min(hi, std::max(lo, a)); }

constexpr double kTurnsAway = 0.1;              // m it may take to turn away from what came into the box
constexpr double kLooked = 6.0;                  // m ahead in which each place is asked whether it can stop from there
struct Need { double edge, thing; bool clear, parks; bool met(const Room::Least& r, double by = 0) const { return r.edge >= edge - by && r.thing >= thing - by && ((parks ? r.still_slim : r.still_clear) || !clear); } };
// What must be left after s m: the driving box clear, or the true shape while parking, and the table's least to an edge. Who begins with something
// in it comes no nearer, and has as long as the outline needs to leave it.
Need need(const Room::Least& begin, double s, const Bounds& most) {
    const bool parks = most.parks, in = most.since > 0;             // in: it drives, and something came into the box: then out of it, at once
    const double edge = in ? most.edge : begin.edge, thing = in ? most.thing : begin.thing;
    s += most.since;
    const double back = 0.3 * std::max(0.0, s - (in ? kTurnsAway : 0.5)) - (in ? 0.002 : kNotNearer);
    return {std::min(num::road_stop, edge + back), std::min(kAtThing, thing + back) + (in && thing + back > kAtThing ? std::min(0.1, thing + back) - kAtThing : 0.0),
            !most.came && ((parks ? begin.still_slim : begin.still_clear) || s > 0.6), parks};
}
double by_room(const Room::Least& r, double most, bool manoeuvre) {
    if (r.edge < num::road_creep || r.thing < num::thing_creep) return std::min(most, num::speed_creep);
    if (manoeuvre) return most;
    if (r.edge < num::road_slow || r.thing < num::thing_slow) return std::min(most, num::speed_slow);
    return most;
}
// Whether it is the chair that comes nearer: with them where they are then, would it be farther off had it stayed where it stands? Who walks up to it from
// aside or behind is not its doing; a flank that swings towards somebody who stands beside it is, wherever they are. (The reference asks only for those ahead.)
bool nears(const chair::Pose2& stays, double far, double x, double y, double r) { double ahead; return far < gap(stays, x, y, r, ahead) - 0.01; }
// Whether the chair must stand for somebody: the last check lets nobody into the driving box, nor nearer to the outline than person_stop, whichever is more;
// and a way that it must refuse is no plan, so plan_spare more.
bool stands_for(const chair::Pose2& p, double x, double y, double r) {
    constexpr double front = std::max(num::box_front, num::hull_front + num::person_stop), rear = std::max(num::box_rear, num::hull_rear + num::person_stop),
                     side = std::max(num::box_side, num::hull_side + num::person_stop);
    const double c = std::cos(p.heading), s = std::sin(p.heading), dx = x - p.x, dy = y - p.y, a = dx * c + dy * s, b = -dx * s + dy * c;
    return std::hypot(a - clip(a, -rear, front), b - clip(b, -side, side)) < r + num::plan_spare;
}
double by_person(double far, double most) {
    return far < num::person_stop ? 0.0 : far < num::person_creep ? std::min(most, num::speed_creep) : far < num::person_slow ? std::min(most, num::speed_slow) : most;
}
// How fast it may be at a place with this bend: so that it still comes to rest before anything if it goes on in the same bend. The last check before
// the wheels asks exactly that of every command; a way that counts on turning in later is refused there.
constexpr double kReact = num::brake_delay + 0.1;               // s: and a command's and a plan's turn
constexpr double kInch = 0.06;                                  // m/s: so slowly it may always turn on
double by_stop(const Room& room, const Room::Least& begin, const chair::Pose2& from, double k, int dir, double gone, double most, const Bounds& bounds) {
    constexpr double kOne = 0.05;
    const double far = most * kReact + most * most / (2 * num::decel_sure);
    chair::Pose2 p = from;
    Room::Least now = room.hull(p);
    double left = 0, one = kOne;
    for (; left < far; left += one) {
        // as far as nothing can come into the box meanwhile: no point of it moves faster than that
        one = std::min(std::max(kOne, (std::min(now.edge, now.thing) - 0.21) / (1 + 1.1 * std::abs(k))), std::max(kOne, std::min(0.5, far - left)));
        const double ds = dir * one, mid = p.heading + 0.5 * k * ds;
        p.x += ds * std::cos(mid); p.y += ds * std::sin(mid); p.heading += k * ds;
        now = room.hull(p);
        if (!need(begin, gone + left + one, bounds).met(now)) break;
    }
    if (left >= far) return most;
    return std::max(kInch, num::decel_sure * (std::sqrt(kReact * kReact + 2 * left / num::decel_sure) - kReact));
}
constexpr double kOwn = 0.3;                    // from here on it is the chair that drives at them, and not they who come from aside or behind
}  // namespace

chair::Pose2 Lane::at(double s) const {
    const double q = clip(s / kStep, 0, n - 1);
    const int i = std::min(int(q), std::max(0, n - 2)), j = std::min(i + 1, n - 1);
    const double f = q - i;
    return {x[i] + f * (x[j] - x[i]), y[i] + f * (y[j] - y[i]), chair::wrap(h[i] + f * chair::wrap(h[j] - h[i]))};
}
double Lane::bend(double s) const {
    const double q = clip(s / kStep, 0, n - 1);
    const int i = std::min(int(q), std::max(0, n - 2)), j = std::min(i + 1, n - 1);
    return k[i] + (q - i) * (k[j] - k[i]);
}

double gap(const chair::Pose2& p, double x, double y, double r, double& ahead) {
    const double c = std::cos(p.heading), s = std::sin(p.heading), dx = x - p.x, dy = y - p.y, a = dx * c + dy * s, b = -dx * s + dy * c;
    const double i = a - clip(a, -num::hull_rear, num::hull_front), j = b - clip(b, -num::hull_side, num::hull_side), far = std::hypot(i, j);
    ahead = far > 1e-9 ? i / far : a > kMid ? 1.0 : -1.0;
    return far - r;
}

double crossed(const State& s, const chair::Plan& plan, const Passer* who, int passers) {
    constexpr double kFor = 3.0, kStep = 0.1;       // s: farther on nobody goes on as they do
    const bool drives = plan.n_way > 0;
    const int n = int(drives ? plan.n_way : plan.n_stop);
    double least = 1.0;
    for (int i = 0; i < passers; ++i) {
        const Passer& o = who[i];
        const double fast = std::hypot(o.vx, o.vy), along = std::abs(chair::wrap(std::atan2(o.vy, o.vx) - s.p.heading));
        if (fast < 0.3 || along < 0.45 || along > 2.3) continue;                 // they stand, go the chair's way, or come towards it: that is for the sharing
        for (double t = 0.3; t < kFor; t += kStep) {
            const double x = o.x + o.vx * t, y = o.y + o.vy * t;
            chair::Pose2 p = s.p;
            int k = 0;
            while (k + 1 < n && (drives ? plan.way[size_t(k + 1)].t : plan.stop[size_t(k + 1)].t) <= t) ++k;
            if (n) { const chair::PlanPoint& q = drives ? plan.way[size_t(k)] : plan.stop[size_t(k)]; p = {q.x, q.y, q.heading}; }
            if (std::abs(x - p.x) > 2.2 || std::abs(y - p.y) > 2.2) continue;
            double ahead;
            least = std::min(least, gap(p, x, y, o.r, ahead));
        }
    }
    return least;
}

State after(const State& a, double dt) {
    State b = a;
    const double mid = a.p.heading + 0.5 * a.w * dt;
    b.p.x += a.v * dt * std::cos(mid); b.p.y += a.v * dt * std::sin(mid); b.p.heading = chair::wrap(a.p.heading + a.w * dt);
    return b;
}

namespace {
struct Braking {
    State s; double k, delay = 0, t = 0;
    // one step of a stop: the sure braking; the turning goes down with the speed, no faster than it can. The points are what is asked of the
    // wheels, so they begin to brake at once: a delay in them would begin anew with every plan, and it would never brake. To judge where it
    // comes to rest the delay counts.
    void step(double dt) {
        const double v0 = s.v, w0 = s.w;
        t += dt;
        const double off = num::decel_sure * clip(t - delay, 0.0, dt);
        s.v = std::copysign(std::max(0.0, std::abs(v0) - off), v0);
        const double want = k * s.v, most = num::turn_accel_max * dt;
        s.w = w0 + clip(want - w0, -most, most);
        if (s.v == 0 && std::abs(s.w) < most) s.w = 0;
        const double v = 0.5 * (v0 + s.v), w = 0.5 * (w0 + s.w), mid = s.p.heading + 0.5 * w * dt;
        s.p.x += v * dt * std::cos(mid); s.p.y += v * dt * std::sin(mid); s.p.heading = chair::wrap(s.p.heading + w * dt);
    }
    bool rests() const { return s.v == 0 && s.w == 0; }
};
double time_to_rest(const State& s) {
    return std::max(num::brake_delay + std::abs(s.v) / num::decel_sure, std::abs(s.w) / num::turn_accel_max) + 0.1;
}
}  // namespace

void rest(const State& s, const Room* room, const Passer* who, int passers, chair::Plan& out) {
    const double bend = std::abs(s.v) > 0.05 ? clip(s.w / s.v, -1 / num::turn_radius_min, 1 / num::turn_radius_min) : 0.0;
    const double end = time_to_rest(s);
    double best = bend;
    if (room && std::abs(s.v) > 0.05) {         // straight into something, and a little to the side not: to the side
        double most = -1e9;
        for (double more : {0.0, 0.3, -0.3, 0.6, -0.6}) {
            Braking b{s, clip(bend + more, -1 / num::turn_radius_min, 1 / num::turn_radius_min), num::brake_delay};
            double least = 1e9;
            while (!b.rests() && b.t < end + 1) {
                for (int i = 0; i < 5; ++i) b.step(0.02);
                const Room::Least r = room->hull(b.s.p);
                least = std::min(least, std::min(r.edge, r.thing));
                for (int i = 0; i < passers; ++i) {
                    double ahead;
                    const double far = gap(b.s.p, who[i].x + who[i].vx * b.t, who[i].y + who[i].vy * b.t, who[i].r, ahead);
                    if (ahead * (s.v > 0 ? 1 : -1) > kOwn) least = std::min(least, far);
                }
            }
            least = std::min(least, 0.1);       // enough is enough: then the bend it is on
            if (least > most + 0.02) { most = least; best = clip(bend + more, -1 / num::turn_radius_min, 1 / num::turn_radius_min); }
        }
    }
    const int n = int(out.stop.size());
    const double dt = std::max(kDt, end / (n - 2));
    Braking b{s, best};
    out.n_stop = 0;
    for (int i = 0; i < n; ++i) {
        const bool last = b.rests() || i == n - 1;
        out.stop[out.n_stop++] = {float(i * dt), float(b.s.p.x), float(b.s.p.y), float(b.s.p.heading), last ? 0.0f : float(b.s.v), last ? 0.0f : float(b.s.w)};
        if (last && i) break;
        for (int k = 0; k < 10; ++k) b.step(dt / 10);
    }
}

void rest(const State& s, const Lane& lane, chair::Plan& out) {
    const double v0 = std::abs(s.v), end = time_to_rest(s);
    const int n = int(out.stop.size());
    const double dt = std::max(kDt, end / (n - 2));
    out.n_stop = 0;
    for (int i = 0; i < n; ++i) {
        const double t = i * dt, b = std::min(t, v0 / num::decel_sure), v = v0 - num::decel_sure * b, gone = v0 * b - 0.5 * num::decel_sure * b * b;
        const chair::Pose2 p = lane.at(gone);
        const bool last = v <= 1e-9 || i == n - 1;
        const double u = last ? 0.0 : lane.dir * v;
        out.stop[out.n_stop++] = {float(t), float(p.x), float(p.y), float(p.heading), float(u), float(i ? lane.bend(gone) * u : s.w)};
        if (last && i) break;
    }
}

// Both laws of steering give a bend; this drives it: no sharper than a car's, no faster changed than the turning allows at that speed.
namespace {
struct Car {
    Lane& lane; double x, y, h, k; bool stands;           // a leg of a manoeuvre begins: its bend can be any at once. Not on a line: among people the front would swing round at every start
    double v0, later, slow = 0;                                 // the speed now and farther on, and how fast from one to the other
    double v(double gone) const { return std::max(later, std::sqrt(std::max(0.0, v0 * v0 - 2 * slow * gone))); }
    Car(const State& s, double speed, double then, Lane& l, int dir, bool leg) : lane(l), x(s.p.x), y(s.p.y), h(s.p.heading), stands(leg && std::abs(s.v) <= 0.1) {
        const double sharp = 1 / num::turn_radius_min, now = std::max(speed, 0.2);
        v0 = now; later = std::min(now, std::max(then, 0.2)); slow = num::decel_comfort;
        k = clip(std::abs(s.v) <= 0.1 ? 0.0 : s.w / s.v, -sharp, sharp);
        lane.dir = dir; lane.n = 0; lane.ends = false; lane.slows = later < now;
        put();
    }
    // 1/m2: how fast the bend can change where it is now
    double change() const { const double u = v((lane.n - 1) * Lane::kStep); return clip((num::turn_accel_max - num::accel_max / num::turn_radius_min) / (u * u), 0.3, 25.0); }
    void put() { const int i = lane.n++; lane.x[i] = x; lane.y[i] = y; lane.h[i] = chair::wrap(h); lane.k[i] = k; }
    void go(double want) {
        const double sharp = 1 / num::turn_radius_min, ds = lane.dir * Lane::kStep, was = stands ? clip(want, -sharp, sharp) : k;
        want = clip(want, -sharp, sharp);
        const double rate = Lane::kStep * change();
        k = stands ? want : k + clip(want - k, -rate, rate);
        if (stands) { lane.k[0] = k; stands = false; }
        const double turn = 0.5 * (was + k) * ds, mid = h + 0.5 * turn;
        x += ds * std::cos(mid); y += ds * std::sin(mid); h += turn;
        put();
    }
};
}  // namespace

void steer(const State& s, const double (*way)[2], int n, double speed, double later, double length, bool ends, Lane& lane) {
    Car car(s, speed, later, lane, 1, false);
    constexpr double LOOK = 0.7, GAIN = 2.0;    // m ahead on the way; rad/s per rad askew: as the reference's chair steers
    int seg = 0; double along = 0, best = 1e18;
    const auto reach = [&](double mx, double my) {              // the nearest place of the way, from the last one on
        best = 1e18;
        int found = seg; double part = along;
        double gone = 0;
        for (int i = seg; i + 1 < n && gone < 1.5; ++i) {
            const double ex = way[i + 1][0] - way[i][0], ey = way[i + 1][1] - way[i][1], l2 = ex * ex + ey * ey;
            double t = l2 > 0 ? clip(((mx - way[i][0]) * ex + (my - way[i][1]) * ey) / l2, 0, 1) : 0;
            if (i == seg) t = std::max(t, along);
            const double d = std::hypot(way[i][0] + t * ex - mx, way[i][1] + t * ey - my);
            if (d < best) { best = d; found = i; part = t; }
            gone += std::sqrt(l2);
        }
        seg = found; along = part;
    };
    double turned = 0;
    while (lane.n < Lane::kMost && (lane.n - 1) * Lane::kStep < length) {
        const double mx = car.x + kMid * std::cos(car.h), my = car.y + kMid * std::sin(car.h);
        reach(mx, my);
        if (seg + 2 >= n && along >= 1.0 - 1e-6) { lane.ends = ends; break; }
        double left = LOOK, tx = way[n - 1][0], ty = way[n - 1][1];
        bool over = true;
        for (int i = seg; i + 1 < n; ++i) {
            const double ex = way[i + 1][0] - way[i][0], ey = way[i + 1][1] - way[i][1], l = std::hypot(ex, ey), from = i == seg ? along * l : 0;
            if (l - from >= left) { const double t = (from + left) / l; tx = way[i][0] + t * ex; ty = way[i][1] + t * ey; over = false; break; }
            left -= l - from;
        }
        if (over && n > 1) {                    // past the end: straight on, or it would turn to a point beside it
            const double ex = way[n - 1][0] - way[n - 2][0], ey = way[n - 1][1] - way[n - 2][1], l = std::hypot(ex, ey);
            if (l > 1e-9) { tx += ex / l * left; ty += ey / l * left; }
        }
        double off = chair::wrap(std::atan2(ty - my, tx - mx) - car.h);
        if (std::abs(off) > 2.6 && turned * off < 0) off = -off;                // behind it: it goes on turning the way it began
        turned = off;
        off -= 0.5 * car.k * std::abs(car.k) / car.change();    // it turns on by so much until the bend is undone
        car.go(GAIN * off / std::max(car.v((lane.n - 1) * Lane::kStep), 0.6));
    }
}

void steer(const State& s, const chair::Pose2* leg, int n, int dir, int& from, Lane& lane) {
    Car car(s, 0.2, 0.2, lane, dir, true);
    if (n < 2) { lane.ends = true; return; }
    const auto past = [&](const chair::Pose2& q) { return dir * ((car.x - q.x) * std::cos(q.heading) + (car.y - q.y) * std::sin(q.heading)); };
    int i = std::min(std::max(0, from), n - 2);
    bool first = true;
    while (lane.n < Lane::kMost) {
        while (i + 2 < n && past(leg[i + 1]) >= 0) ++i;
        if (first) { from = i; first = false; }
        const chair::Pose2 &a = leg[i], &b = leg[i + 1];
        const double unit = std::max(1e-3, std::hypot(b.x - a.x, b.y - a.y)), over = past(b);
        if (i + 2 >= n && over >= -0.5 * Lane::kStep) { lane.ends = true; break; }
        const double part = clip(1 + over / unit, 0, 1), turn = chair::wrap(b.heading - a.heading), want = a.heading + part * turn;
        const double beside = -(car.x - a.x - part * (b.x - a.x)) * std::sin(want) + (car.y - a.y - part * (b.y - a.y)) * std::cos(want);
        const double off = chair::wrap(car.h - want);
        // the reference's Tracker: 1/m2, 1/m. On the last half metre it is the heading that it ends with that counts more than a centimetre beside
        const bool ending = std::hypot(leg[n - 1].x - car.x, leg[n - 1].y - car.y) < 0.5;
        car.go(dir * turn / unit - (ending ? 14 : 20) * beside - dir * (ending ? 18 : 9) * off);
    }
}

Drive drive(const State& s, const Lane& lane, const Bounds& most, const Room& room, const Passer* who, int passers, chair::Plan& out) {
    Drive d;
    out.n_way = 0;
    const int n = lane.n;
    const double u0 = lane.dir * s.v;
    if (n < 2 || u0 < -0.03) return d;          // it still rolls the other way: first it stops
    std::array<double, Lane::kMost> cap, allowed;
    const Room::Least begin = room.hull({lane.x[0], lane.y[0], lane.h[0]});
    int end = n - 1;                            // it stands there at the latest
    for (int i = 0; i < n; ++i) {
        const Room::Least r = i ? room.hull({lane.x[i], lane.y[i], lane.h[i]}) : begin;
        const Need q = need(begin, i * Lane::kStep, most);
        if (i && !q.met(r)) { end = i - 1; d.held = r.thing < q.thing || (r.edge >= q.edge && r.thing < r.edge) ? Held::thing : Held::edge; break; }
        cap[i] = std::min(by_room(r, num::speed_max, most.manoeuvre), lane.k[i] != 0 ? num::turn_max / std::abs(lane.k[i]) : 1e9);
        if (i && lane.slows) cap[i] = std::min(cap[i], std::sqrt(num::turn_accel_max * Lane::kStep / std::max(1e-6, std::abs(lane.k[i] - lane.k[i - 1]))));
    }
    constexpr int kEach = 3;                    // points of the lane that share one look at the stop
    for (int i = 0; i < end; i += kEach) {
        const double fastest = std::min(std::max(most.v, u0), std::sqrt(u0 * u0 + 2 * num::accel_max * i * Lane::kStep) + 0.05);
        if (i * Lane::kStep > kLooked) break;
        const double may = by_stop(room, begin, {lane.x[i], lane.y[i], lane.h[i]}, lane.k[i], lane.dir, i * Lane::kStep, fastest, most);
        if (may < fastest) for (int j = std::max(0, i - 1); j < std::min(end, i + kEach); ++j) cap[j] = std::min(cap[j], may);
    }
    d.free = end * Lane::kStep;
    cap[end] = 0;
    std::array<double, 48> gone{}, fast{};
    const int steps = int(out.way.size());
    for (int round = 0;; ++round) {
        double brake = num::decel_comfort;
        for (;; brake = std::min(num::decel_sure, brake + 0.06)) {              // planned; harder only as far as it must
            allowed[end] = 0;
            for (int i = end - 1; i >= 0; --i) allowed[i] = std::min(cap[i], std::sqrt(allowed[i + 1] * allowed[i + 1] + 2 * brake * Lane::kStep));
            if (u0 <= allowed[0] + 0.01 || brake == num::decel_sure) break;
        }
        double at = 0, u = std::max(0.0, u0);
        gone[0] = 0; fast[0] = u;
        for (int k = 1; k < steps; ++k) {
            for (int q = 0; q < 4; ++q) {
                const double dt = kDt / 4, next = std::min(at + u * dt, end * Lane::kStep), f = next / Lane::kStep;
                const int i = std::min(int(f), end), j = std::min(i + 1, end);
                const double may = std::sqrt(std::max(0.0, allowed[i] * allowed[i] + (f - i) * (allowed[j] * allowed[j] - allowed[i] * allowed[i])));
                double v = std::min(u + num::accel_max * dt, may);
                if (v > most.v) v = std::max(most.v, std::min(v, u - (most.hard ? num::decel_sure : num::decel_comfort) * dt));             // a wish: reached by a planned braking
                v = std::max(v, u - num::decel_sure * dt);
                at += 0.5 * (u + v) * dt; u = v;
            }
            gone[k] = at; fast[k] = u;
        }
        // it cannot stop any more before what is in the way
        if (u0 * u0 / (2 * num::decel_sure) > end * Lane::kStep + 0.03) return d;
        bool changed = false;
        for (int k = 1; k < steps && !changed; ++k) {
            if (fast[k] < 0.01) continue;
            const chair::Pose2 p = lane.at(gone[k]);
            for (int i = 0; i < passers; ++i) {
                double ahead, now;
                const double t = k * kDt, px = who[i].x + who[i].vx * t, py = who[i].y + who[i].vy * t;
                if (std::abs(px - p.x) > 2 || std::abs(py - p.y) > 2) continue;
                const double far = gap(p, px, py, who[i].r, ahead);
                if (far >= num::person_slow) continue;
                const bool alone = !nears(s.p, far, px, py, who[i].r);                                                // they come as near to a chair that stands
                if (alone && !most.comes) continue;
                if (far > gap({s.p.x, s.p.y, s.p.heading}, who[i].x, who[i].y, who[i].r, now) - 0.01) continue;      // no nearer than now: it may leave them
                const double may = alone ? std::max(num::speed_creep, by_person(far, most.v)) : stands_for(p, px, py, who[i].r) ? 0.0 : by_person(far, most.v);
                if (fast[k] <= may + 0.02) continue;
                const int i0 = int(gone[k] / Lane::kStep), i1 = std::min(end, i0 + 6);
                if (may == 0) { end = std::max(0, std::min(end, i0 - (round > 6 ? 3 : 1))); cap[end] = 0; d.held = Held::person; d.who = who[i].id; }
                else { if (d.held == Held::no) { d.held = Held::person; d.who = who[i].id; } for (int j = std::max(0, i0 - 1); j <= i1; ++j) cap[j] = std::min(cap[j], may); }
                changed = true;
                break;
            }
        }
        if (!changed) break;
        if (round == 14) { end = 0; cap[0] = 0; if (u0 > 0.1) return d; }       // it finds no end: then it stands
        if (round > 14) break;
    }
    d.ok = true;
    d.length = gone[steps - 1];
    if (d.length < 0.02) return d;              // it stands: nothing to drive
    // the points: the turning follows the lane, from what it is now, no faster than it can
    double w = s.w;
    for (int k = 0; k < steps; ++k) {
        const chair::Pose2 p = lane.at(gone[k]);
        const double v = lane.dir * fast[k], want = lane.bend(gone[k]) * v;
        if (k) w += clip(want - w, -num::turn_accel_max * kDt, num::turn_accel_max * kDt);
        out.way[k] = {float(k * kDt), float(p.x), float(p.y), float(p.heading), float(v), float(w)};
    }
    out.n_way = steps;
    return d;
}

bool holds(const State& s, const chair::Plan& plan, int dir, const Bounds& most, const Room& room, const Passer* who, int passers) {
    const int n = int(plan.n_way);
    if (n < 2) return false;
    const Room::Least begin = room.hull(s.p);
    double gone = 0;
    for (int k = 0; k < n; ++k) {
        const chair::PlanPoint& p = plan.way[k];
        const double v = dir * double(p.v), x = p.x, y = p.y;
        if (!std::isfinite(x + y + p.heading + v + p.w) || v < -0.02) return false;
        if (k) gone += std::hypot(x - plan.way[k - 1].x, y - plan.way[k - 1].y);
        if (k && (v > most.v + 0.02 && v > dir * double(plan.way[k - 1].v))) return false;
        if (k > 5 && std::abs(p.w) > v / num::turn_radius_min + 0.05) return false;              // sharper than a car
        if (std::abs(p.w) > num::turn_max + 0.05 && std::abs(p.w) > std::abs(s.w)) return false;
        const Room::Least r = room.hull({x, y, p.heading});
        const Need q = need(begin, gone, most);
        if (!q.met(r, 0.005)) return false;
        if (k > 5 && v > by_room(r, most.v, most.manoeuvre) + 0.1) return false;
        for (int i = 0; i < passers; ++i) {
            const double t = p.t, px = who[i].x + who[i].vx * t, py = who[i].y + who[i].vy * t;
            if (std::abs(px - x) > 2 || std::abs(py - y) > 2) continue;
            double ahead, now;
            const double far = gap({x, y, p.heading}, px, py, who[i].r, ahead);
            if (far >= num::person_slow || !nears(s.p, far, px, py, who[i].r) || far > gap(s.p, who[i].x, who[i].y, who[i].r, now) - 0.01) continue;
            if (k > 5 && v > (stands_for({x, y, p.heading}, px, py, who[i].r) ? 0.0 : by_person(far, most.v)) + 0.1) return false;
        }
    }
    return true;
}

}  // namespace planner
