#include "guard/last_check.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace guard {
namespace {

using namespace chair;
namespace num = chair::num;

constexpr double kStep = 0.008;            // m: no point of the outline moves farther between two poses
constexpr int kPoses = 1400;
constexpr double kEven = 0.001;             // m that rolling in steps may be off
constexpr double kTouch = 0.002;            // m: nearer than this to the hull counts as at it
constexpr double kReach = 1.0512;          // m: the box's farthest corner from the axle's middle, hypot(box_front, box_side)
constexpr double kStands = 0.05;           // s
constexpr double kWays = 0.008;            // m: what a way between the ones that are looked at may come nearer, and the steps in time
constexpr double kFar = 0.5;               // m: from somebody
constexpr double kStill = 0.005;            // m/s, rad/s: what is left of a stop, and not worth a look
constexpr double kSoon = 20e6;             // ns a stamp may lie ahead of now: the clocks' mapping, never more

struct Rect { double front, rear, left, right; };                       // m from the axle's middle
constexpr Rect kBox{num::box_front, num::box_rear, num::box_side, num::box_side};
constexpr Rect kHull{num::hull_front, num::hull_rear, num::hull_side, num::hull_side};
constexpr double kMargin = num::box_rear - num::hull_rear;               // the least of the box's over the hull
// For people: nowhere nearer than person_stop, and behind the box is less than that off the hull.
constexpr Rect kAmong{num::box_front > num::hull_front + num::person_stop ? num::box_front : num::hull_front + num::person_stop,
                      num::box_rear > num::hull_rear + num::person_stop ? num::box_rear : num::hull_rear + num::person_stop, num::box_side, num::box_side};

struct At { double x, y, h, c, s, t, way; };                             // t: s after the pose; way: m its outline moved at most
struct Roll { int n = 0, now = 0; std::array<At, kPoses> p; };

// Things in this order: each has its own room beside the chair, when it stands too near already.
enum Group { kGround, kThing, kSector, kGroups };

struct Hit { int k = std::numeric_limits<int>::max(); Reason why = Reason::none; double x = 0, y = 0; };

At between(const At& a, const At& b, double f) {
    const double h = a.h + f * (b.h - a.h);
    return {a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), h, std::cos(h), std::sin(h), a.t + f * (b.t - a.t), a.way + f * (b.way - a.way)};
}
// (c, s) turned on by the small angle a (a step's, under 0.1 rad: right to 1e-13), for a tenth of what sin and cos cost.
void turn_on(double& c, double& s, double a) {
    const double q = a * a, sa = a * (1 - q / 6 * (1 - q / 20 * (1 - q / 42))), ca = 1 - q / 2 * (1 - q / 12 * (1 - q / 30)), was = c;
    c = c * ca - s * sa; s = s * ca + was * sa;
}
double near_to(double v, double goal, double most) { return v + std::clamp(goal - v, -most, most); }
// tail: a stop's last piece goes no faster than what is left of the speed in so many seconds.
double toward(double v, double goal, double up, double down, double dt, double tail = 0) {
    if (tail > 0 && (std::fabs(goal) < std::fabs(v) || v * goal < 0)) {     // and before it goes the other way
        const double left = std::fabs(v - (goal * v > 0 ? goal : 0.0));
        if (left > kStill) down = std::min(down, left / std::max(tail, dt));
    }
    if (v * goal < 0) {                                                  // the other way: first to a stand
        const double left = std::fabs(v) - down * dt;
        return left > 0 ? std::copysign(left, v) : near_to(0, goal, up * (dt - std::fabs(v) / down));
    }
    return near_to(v, goal, (std::fabs(goal) < std::fabs(v) ? down : up) * dt);
}

// A square of half width h, turned by (c, s), against the outline at `a`: metres between them along the axis that parts
// them best. Never more than the true distance; <= 0 exactly when they overlap.
double apart(const At& a, const Rect& r, double px, double py, double h, double c, double s) {
    const double dx = px - a.x, dy = py - a.y;
    const double hx = (r.front + r.rear) / 2, hy = (r.left + r.right) / 2;
    const double bx = a.c * dx + a.s * dy - (r.front - r.rear) / 2, by = -a.s * dx + a.c * dy - (r.left - r.right) / 2;
    const double cr = a.c * c + a.s * s, sr = a.c * s - a.s * c;         // the square's direction seen from the chair
    const double ac = std::fabs(cr), as = std::fabs(sr), e = h * (ac + as);
    return std::max({std::fabs(bx) - hx - e, std::fabs(by) - hy - e,
                     std::fabs(cr * bx + sr * by) - h - (hx * ac + hy * as),
                     std::fabs(-sr * bx + cr * by) - h - (hx * as + hy * ac)});
}

struct Square { double x, y, h, c, s; Group g; Reason why; bool road; };

// Metres between the two, exactly; 0 when they overlap. Of two convex shapes apart a corner is always among the nearest.
double space(const At& a, const Rect& r, const Square& q) {
    if (apart(a, r, q.x, q.y, q.h, q.c, q.s) <= 0) return 0;
    double best = 1e18;
    for (const double i : {-1.0, 1.0}) for (const double j : {-1.0, 1.0}) {
        const double dx = q.x + q.h * (i * q.c - j * q.s) - a.x, dy = q.y + q.h * (i * q.s + j * q.c) - a.y;
        const double bx = a.c * dx + a.s * dy, by = -a.s * dx + a.c * dy;
        best = std::min(best, std::hypot(std::max({bx - r.front, -r.rear - bx, 0.0}), std::max({by - r.left, -r.right - by, 0.0})));
        const double x = i > 0 ? r.front : -r.rear, y = j > 0 ? r.left : -r.right, ex = a.x + a.c * x - a.s * y - q.x, ey = a.y + a.s * x + a.c * y - q.y;
        best = std::min(best, std::hypot(std::max(std::fabs(q.c * ex + q.s * ey) - q.h, 0.0), std::max(std::fabs(-q.s * ex + q.c * ey) - q.h, 0.0)));
    }
    return best;
}

}  // namespace

void LastCheck::sent(uint64_t now_ns, float v, float w) {
    if (!std::isfinite(v) || !std::isfinite(w)) v = w = 0;
    sent_[n_sent_++ % sent_.size()] = {now_ns, v, w};
    for (size_t i = 0; i < now_.m.size(); ++i) {
        const float now = now_.m[i]; float& most = most_.m[i];
        if (now <= 0) most = 0;                                          // room enough
        else if (most <= 0 || now > most) most = now;
        else if (now < s_.keep * most - 0.02f) most = now / s_.keep;     // that was not the chair: the map changed, or the thing. It has had its share
    }
}

LastCheck::Speed LastCheck::coming(uint64_t now_ns, const PoseAt& pose) const {
    if (!pose.t_ns || !now_ns || pose.t_ns > now_ns + uint64_t(kSoon) || !std::isfinite(pose.v) || !std::isfinite(pose.w)) return {};
    const double end = (pose.t_ns < now_ns ? double(now_ns - pose.t_ns) * 1e-9 : 0.0) + num::brake_delay + s_.late;
    if (end > num::pose_age_max + num::brake_delay + s_.late) return {};
    double v = pose.v, w = pose.w, gv = v, gw = w, t = 0;
    const auto until = [&](double to) { if (to <= t) return; v = toward(v, gv, num::decel_sure, num::decel_sure, to - t); w = toward(w, gw, num::turn_accel_max, num::turn_accel_max, to - t); t = to; };
    for (uint32_t i = n_sent_ - std::min<uint32_t>(n_sent_, uint32_t(sent_.size())); i != n_sent_; ++i) {
        const Sent& c = sent_[i % sent_.size()];
        if (c.t_ns > now_ns || double(now_ns - c.t_ns) > 1e9) continue;
        until(end - double(now_ns - c.t_ns) * 1e-9);                     // it changes nothing before it takes effect
        gv = c.v; gw = c.w;
    }
    until(end);
    return {float(v), float(w)};
}

chair::Check LastCheck::check(uint64_t now_ns, const PoseAt& pose, const MapView& map, const Tracks& tracks, const Nears& nears,
                              float v, float w, bool by_hand, bool parks) {
    if (by_hand && std::isfinite(v) && std::isfinite(w)) {               // a person may turn faster than the chair would by itself
        v = std::clamp(v, -float(num::speed_max), float(num::speed_max)); w = std::clamp(w, -float(num::turn_max), float(num::turn_max));
    }
    Check c = look(now_ns, pose, map, tracks, nears, v, w, parks);
    if (c.result == CheckResult::stopped && by_hand) c.result = CheckResult::warned;
    const bool goes = c.result != CheckResult::stopped;
    sent(now_ns, goes ? v : 0.0f, goes ? w : 0.0f);
    return c;
}

namespace {

// One question: everything it needs, on the stack.
struct Look {
    const CheckSettings& set;
    const PoseAt& pose;
    // Nobody knows yet how the chair turns while it brakes. The turn may fade at the rate assumed; it may stay, when every wheel
    // brakes as hard as it can, until the inner one stands; or it is gone as fast as the wheels can do that. What passes, passes
    // all three, and what lies between them (the drawn worlds look there, too).
    enum { kFades, kStays, kGone, kFull };
    std::array<Roll, kFull> full;
    std::array<Roll, kFull> weak;          // again with a share of the braking; kGone with no wheel late: nothing turns away from a road less
    int ways = kFull;                      // 1: it goes straight, they are all the same
    Hit hit;
    double have[kGroups][4] = {};          // the room beside the hull where it is less than the box wants; 0: enough
    double room[kGroups][4];               // front, rear, left, right: the box, or less where something is nearer already

    const bool tight;
    Rect park;                             // the outline and park_room; the sides only where no caster is
    explicit Look(const CheckSettings& s, const PoseAt& p, bool t) : set(s), pose(p), tight(t) {
        constexpr double m = num::park_room;
        park = {std::min(num::hull_front + m, num::box_front), std::min(num::hull_rear + m, num::box_rear), std::min(num::hull_side + m, num::box_side), std::min(num::hull_side + m, num::box_side)};
        for (auto& g : room) { g[0] = t ? park.front : num::box_front; g[1] = t ? park.rear : num::box_rear; g[2] = g[3] = num::box_side; }
    }
    Rect rect(Group g) const { return {room[g][0], room[g][1], room[g][2], room[g][3]}; }
    // Metres to the shape that counts, not more than the truth: the box with the room there is, or the chair's own.
    double free(const At& a, const Rect& box, double x, double y, double h, double c, double s) const {
        const double whole = apart(a, box, x, y, h, c, s);
        if (!tight || &box == &kHull || whole > 0) return whole;
        double best = apart(a, {box.front, box.rear, std::min(box.left, park.left), std::min(box.right, park.right)}, x, y, h, c, s);
        for (const double side : {1.0, -1.0}) {
            const double px = a.x + a.c * num::caster_x - a.s * side * num::caster_y - x, py = a.y + a.s * num::caster_x + a.c * side * num::caster_y - y;
            const double qx = c * px + s * py, qy = -s * px + c * py;    // the swivel seen from the square
            best = std::min(best, std::max(whole, std::hypot(std::max(std::fabs(qx) - h, 0.0), std::max(std::fabs(qy) - h, 0.0)) - num::caster_swing - num::park_room));
        }
        return best;
    }

    // Inside the shape already, and the outline comes no nearer to it on this whole way: getting out is always allowed.
    bool leads_away(const Roll& r, const Square& q) const {
        const At& a0 = r.p[r.now];
        if (free(a0, {num::box_front, num::box_rear, num::box_side, num::box_side}, q.x, q.y, q.h, q.c, q.s) > kEven) return false;
        const double now = space(a0, kHull, q);
        for (int k = r.now + 1; k < r.n; ++k) if (space(r.p[k], kHull, q) < now - 1e-4) return false;
        return now > 0;
    }

    // The first pose, not after `hit`, at which the square is touched; `from`: poses before it are past.
    void against(const Roll& r, const Rect& body, const Square& q) {
        const At& a0 = r.p[r.now];
        // It is under the hull now, or as good as. Ground nobody saw carries the chair: it stands there. Anything else can
        // only be a cell's width, or the chair stands on it: then it may leave it, and never go deeper.
        const double now = apart(a0, kHull, q.x, q.y, q.h, q.c, q.s);
        const bool under = now <= kTouch;
        if (now <= 0 && q.why == Reason::unknown_ground && q.g == kGround) return;
        const Rect& b0 = under ? kHull : body; const Rect* b = &b0;
        double least = !under ? 0.0 : -now > 2 * q.h ? 1e9 : now - 2e-4;
        // At the edge of its room from the beginning: then any step nearer is one too many, and standing is none.
        const double start = under ? 0.0 : free(a0, *b, q.x, q.y, q.h, q.c, q.s);
        const bool edge = !under && start <= kEven;
        if (edge && start >= -1e-6) least = -1e-5;
        else if (edge) { b = &kHull; least = now - 1e-4; }               // aslant off a corner: no side's room leaves it out
        const int last = std::min(r.n - 1, hit.k);
        for (int k = r.now; k <= last;) {
            const double gap = free(r.p[k], *b, q.x, q.y, q.h, q.c, q.s) - least;
            const double half = k + 1 < r.n ? (r.p[k + 1].way - r.p[k].way) / 2 : 0;
            bool touch = gap <= (under || edge ? 0.0 : kEven);
            if (!touch && !under && !edge && gap <= half)                         // between this pose and the next?
                for (int i = 1; i < 8 && !touch; ++i)
                    touch = free(between(r.p[k], r.p[k + 1], i / 8.0), *b, q.x, q.y, q.h, q.c, q.s) <= half / 8 + kEven;
            if (touch) {
                if (!under && &body != &kHull && leads_away(r, q)) return;
                if (k < hit.k) hit = {k, q.why, q.x, q.y};
                return;
            }
            const double reach = r.p[k].way + std::max(gap - kStep / 2, 0.0);   // no nearer before its outline moved so far
            int j = k + 1;
            while (j <= last && r.p[j].way < reach) ++j;
            k = j;
        }
    }

    // What is inside the box already takes the room on the side where it leaves most, and only from its own kind.
    void make_room(const Roll& r, const Square& q) {
        const At& a = r.p[r.now];
        const Rect whole{tight ? park.front : num::box_front, tight ? park.rear : num::box_rear, num::box_side, num::box_side};
        if (free(a, whole, q.x, q.y, q.h, q.c, q.s) > kStep / 2 || apart(a, kHull, q.x, q.y, q.h, q.c, q.s) <= kTouch) return;
        const double dx = q.x - a.x, dy = q.y - a.y, bx = a.c * dx + a.s * dy, by = -a.s * dx + a.c * dy;
        const double e = q.h * (std::fabs(a.c * q.c + a.s * q.s) + std::fabs(a.c * q.s - a.s * q.c));
        const double free[4] = {bx - e - num::hull_front, -bx - e - num::hull_rear, by - e - num::hull_side, -by - e - num::hull_side};
        static constexpr double hull[4] = {num::hull_front, num::hull_rear, num::hull_side, num::hull_side};
        const int i = int(std::max_element(free, free + 4) - free);
        if (free[i] <= 0) return;                                        // only aslant is it free: against() looks after that
        const double d = free[i];
        have[q.g][i] = have[q.g][i] > 0 ? std::min(have[q.g][i], d) : d;
        room[q.g][i] = hull[i];                                          // settled below, when all are seen
    }
    // Where it goes to it comes no nearer. Beside and behind it a share, for the tail swings when it turns away.
    void settle_room(const float* most, bool ahead, bool back) {
        const double full[4] = {tight ? park.front : num::box_front, tight ? park.rear : num::box_rear, num::box_side, num::box_side};
        static constexpr double hull[4] = {num::hull_front, num::hull_rear, num::hull_side, num::hull_side};
        for (int g = 0; g < kGroups; ++g)
            for (int i = 0; i < 4; ++i)
                if (have[g][i] > 0) {
                    const bool going = (i == 0 && ahead) || (i == 1 && back);
                    const double least = going ? have[g][i] : std::min(have[g][i], set.keep * std::max(have[g][i], double(most[4 * g + i]))) - kTouch / 2;
                    room[g][i] = std::min(full[i], hull[i] + std::max(0.0, least));
                }
    }
};

// Ground the chair may drive on by itself is pavement that was seen, and nothing else (CH-REQ: never onto a road).
bool is_free(Cls c, Use u) { return (c == Cls::floor || c == Cls::ramp) && u == Use::sidewalk; }
Square cell_of(Cls c, Use u, bool seen) {
    Square q{}; q.g = kGround; q.why = Reason::unknown_ground;
    if (!seen || c == Cls::unknown || c > Cls::other_obstacle || u > Use::bike_lane_green) return q;
    if (c == Cls::kerb || c == Cls::stairs_or_drop) { q.why = Reason::step; q.road = true; return q; }
    if (c != Cls::floor && c != Cls::ramp) { q.g = kThing; q.why = c == Cls::person ? Reason::person : Reason::thing; return q; }
    switch (u) {
        case Use::road: case Use::bike_lane: case Use::bike_lane_red: case Use::bike_lane_green: case Use::parking:
            q.why = Reason::road; q.road = true; break;
        case Use::crosswalk: q.why = Reason::crossing; q.road = true; break;
        default: break;                                                  // grass, unknown, other: nobody said it can be driven on
    }
    return q;
}

struct Person { double x, y, vx, vy, pxx, pxy, pyy, sv, r, speed; Reason why; };

// Metres from the outline at `a` to where the person may be t seconds after the pose, t0 more after the set's time:
// anywhere from there straight on, for they may stop, and that wider by what is not known of place and speed.
double to_person(const At& a, const Rect& r, const Person& p, double t, double t0, const CheckSettings& set) {
    const auto in = [&](double x, double y, double& bx, double& by) {
        const double dx = x - a.x, dy = y - a.y;
        bx = a.c * dx + a.s * dy - (r.front - r.rear) / 2; by = -a.s * dx + a.c * dy;
    };
    const double hx = (r.front + r.rear) / 2, hy = r.left;
    double ax, ay, bx, by;
    in(p.x, p.y, ax, ay); in(p.x + p.vx * (t + t0), p.y + p.vy * (t + t0), bx, by);
    double best = 1e18, nx = 1, ny = 0;
    const auto take = [&](double x, double y) { const double d = x * x + y * y; if (d < best) { best = d; nx = x; ny = y; } };
    const double ux = bx - ax, uy = by - ay, uu = ux * ux + uy * uy;
    // does the line run through the box?
    double lo = 0, hi = 1; bool through = true;
    const double from[2] = {ax, ay}, dir[2] = {ux, uy}, half[2] = {hx, hy};
    for (int i = 0; i < 2 && through; ++i) {
        if (std::fabs(dir[i]) < 1e-9) { through = std::fabs(from[i]) <= half[i]; continue; }
        double l = (-half[i] - from[i]) / dir[i], h = (half[i] - from[i]) / dir[i];
        if (l > h) std::swap(l, h);
        lo = std::max(lo, l); hi = std::min(hi, h); through = lo <= hi;
    }
    if (through) {                                                       // how deep: on the line, the place farthest inside
        double deep = 0;
        for (int i = 0; i <= 8; ++i) {
            const double f = lo + (hi - lo) * i / 8;
            deep = std::max(deep, std::min(hx - std::fabs(ax + f * ux), hy - std::fabs(ay + f * uy)));
        }
        return -p.r - deep;
    }
    for (const auto& e : {std::pair{ax, ay}, std::pair{bx, by}})
        take(e.first - std::clamp(e.first, -hx, hx), e.second - std::clamp(e.second, -hy, hy));
    if (uu > 1e-12)
        for (const double cx : {-hx, hx}) for (const double cy : {-hy, hy}) {
            const double s = std::clamp(((cx - ax) * ux + (cy - ay) * uy) / uu, 0.0, 1.0);
            take(ax + s * ux - cx, ay + s * uy - cy);
        }
    const double d = std::sqrt(best);
    if (d < 1e-9) return -p.r;
    nx /= d; ny /= d;
    const double wx = a.c * nx - a.s * ny, wy = a.s * nx + a.c * ny;
    const double place = set.sure_place * std::sqrt(std::max(0.0, wx * wx * p.pxx + 2 * wx * wy * p.pxy + wy * wy * p.pyy));
    return d - p.r - std::hypot(place, set.sure_speed * p.sv * (t + t0));
}

bool sane(double v) { return std::isfinite(v); }

}  // namespace

chair::Check LastCheck::look(uint64_t now_ns, const PoseAt& pose, const MapView& map, const Tracks& tracks, const Nears& nears,
                             float v, float w, bool parks) const {
    Check out;
    const auto age = [&](uint64_t t) {                                   // s; infinite: not known, or from the future
        if (!t || !now_ns) return std::numeric_limits<double>::infinity();
        if (t > now_ns) return double(t - now_ns) <= kSoon ? 0.0 : std::numeric_limits<double>::infinity();
        return double(now_ns - t) * 1e-9;
    };
    const double pose_age = age(pose.t_ns), map_age = age(map.t_ns), set_age = age(tracks.t_ns);
    out.pose_age_ms = float(std::min(pose_age * 1e3, 1e6)); out.map_age_ms = float(std::min(map_age * 1e3, 1e6));
    out.result = CheckResult::stopped; out.reason = Reason::fault;

    if (!sane(v) || !sane(w) || std::fabs(v) > num::speed_max + 1e-3 || std::fabs(w) > num::turn_max + 1e-3) return out;
    out.reason = Reason::no_pose;
    if (!(pose_age <= num::pose_age_max) || !sane(pose.p.x) || !sane(pose.p.y) || !sane(pose.p.heading) || !sane(pose.v) || !sane(pose.w) ||
        !(pose.sigma_xy >= 0) || !(pose.sigma_heading >= 0) || std::fabs(pose.v) > 4 || std::fabs(pose.w) > 6)
        return out;
    out.reason = Reason::no_map;
    if (!map.valid() || !(map_age <= num::view_age_stop) || map.epoch != pose.epoch || !sane(map.pose.x) || !sane(map.pose.y) ||
        !sane(map.pose.heading) || !sane(map.res) || !sane(map.x0) || !sane(map.y0) || map.nx > 4096 || map.ny > 4096 || map.res < 0.01f || map.res > 0.5f)
        return out;
    if (!(set_age <= num::view_age_stop) || tracks.epoch != pose.epoch || tracks.n > tracks.t.size()) { out.reason = Reason::no_tracks; return out; }
    if (nears.n > nears.r.size()) { out.reason = Reason::fault; return out; }
    // the map lies where the pose says: when that is less sure than the box is wider than the hull, it says nothing
    const double since = std::max(0.0, map_age - pose_age);
    if (pose.sigma_xy * since > kMargin || pose.sigma_heading * since * num::box_front > kMargin) { out.reason = Reason::no_pose; return out; }
    out.reason = Reason::no_tracks;
    for (uint32_t i = 0; i < tracks.n; ++i) {
        const auto& t = tracks.t[i];
        if (!sane(t.x) || !sane(t.y) || !sane(t.vx) || !sane(t.vy) || !sane(t.p_xy) || !(t.p_xx >= 0) || !(t.p_yy >= 0) || !(t.sigma_v >= 0) ||
            !(t.radius >= 0) || !sane(t.p_xx) || !sane(t.p_yy) || !sane(t.sigma_v) || !sane(t.radius))
            return out;
    }

    out.reason = Reason::fault;

    // creeping, now and with everything that is on its way
    bool tight = parks && s_.tight_parking && std::fabs(v) <= num::speed_creep + 1e-3 && std::fabs(pose.v) <= num::speed_creep + 0.05;
    for (const Sent& c : sent_) tight = tight && (!c.t_ns || c.t_ns > now_ns || double(now_ns - c.t_ns) * 1e-9 > pose_age + num::brake_delay + s_.late || std::fabs(c.v) <= num::speed_creep + 1e-3);
    Look l(s_, pose, tight);
    near_ = false;
    // ---- the way: what was sent before, then this one, then the stop
    bool straight = std::fabs(pose.w) < 1e-4f && std::fabs(w) < 1e-4f;
    const auto roll = [&](Roll& r, double share, int how, double tail) {
        struct Goal { double from, v, w; };
        std::array<Goal, 67> g; int n = 0;
        const double delay = num::brake_delay + s_.late, t_now = pose_age;
        g[n++] = {-1e9, pose.v, pose.w};                                 // what it was told before we know: it does that
        const uint32_t have = std::min<uint32_t>(n_sent_, uint32_t(sent_.size()));
        for (uint32_t i = n_sent_ - have; i != n_sent_; ++i) {
            const Sent& c = sent_[i % sent_.size()];
            if (c.t_ns > now_ns || double(now_ns - c.t_ns) > 1e9) continue;
            straight = straight && std::fabs(c.w) < 1e-4f;
            const double from = t_now - double(now_ns - c.t_ns) * 1e-9 + delay;
            if (from <= 0) { g[0].v = c.v; g[0].w = c.w; }               // took effect before the pose was measured
            else g[n++] = {from, c.v, c.w};
        }
        g[n++] = {t_now + delay, v, w};
        g[n++] = {t_now + delay + s_.hold, 0, 0};
        const double turn = how == Look::kGone ? 2 * num::decel_sure / num::track : num::turn_accel_max;
        const double down = num::decel_sure * share, turn_down = turn * share, arm = num::track / 2;
        double x = 0, y = 0, h = 0, ch = 1, sh = 0, sv = pose.v, sw = pose.w, t = 0, way = 0;
        r.n = 0; r.now = -1;
        for (int i = 0;;) {
            if (r.now < 0 && t >= t_now - 1e-9) r.now = r.n;
            if (r.n == kPoses) return false;
            r.p[r.n++] = {x, y, h, ch, sh, t, way};
            while (i + 1 < n && t >= g[i + 1].from - 1e-9) ++i;
            if (i == n - 1 && sv == 0 && sw == 0) {                      // it stands, and for a moment more people come to where it stands: when exactly it does is not known
                if (r.n == kPoses || r.now < 0) return false;
                r.p[r.n] = r.p[r.n - 1]; r.p[r.n++].t += kStands;
                return true;
            }
            const double fast = std::max({std::fabs(sv), i < n - 1 ? std::fabs(g[i].v) : 0.0}) + kReach * std::max(std::fabs(sw), i < n - 1 ? std::fabs(g[i].w) : 0.0);
            double dt = std::min(0.02, kStep / std::max(fast, 1e-3));
            if (i + 1 < n) dt = std::min(dt, g[i + 1].from - t);
            if (r.now < 0) dt = std::min(dt, t_now - t);
            dt = std::max(dt, 1e-6);
            double nv, nw;
            if (how == Look::kStays) {                                   // wheel by wheel
                const double l = toward(sv - sw * arm, g[i].v - g[i].w * arm, num::decel_sure, down, dt, tail), r2 = toward(sv + sw * arm, g[i].v + g[i].w * arm, num::decel_sure, down, dt, tail);
                nv = (l + r2) / 2; nw = (r2 - l) / num::track;
                if (std::fabs(nv) < 1e-9 && std::fabs(nw) < 1e-9) nv = nw = 0;
            } else { nv = toward(sv, g[i].v, num::decel_sure, down, dt, tail); nw = toward(sw, g[i].w, turn, turn_down, dt, tail); }
            const double by = (sv + nv) / 2 * dt, a = (sw + nw) / 2 * dt;
            if (a != 0) turn_on(ch, sh, a / 2);
            x += by * ch; y += by * sh; h += a;
            if (a != 0) turn_on(ch, sh, a / 2);
            t += dt; way += std::fabs(by) + kReach * std::fabs(a);
            sv = nv; sw = nw;
        }
    };
    const double share = std::clamp(double(s_.weak), 0.1, 1.0);
    if (!roll(l.full[0], 1.0, 0, s_.tail) || !roll(l.weak[0], share, 0, s_.tail)) return out;
    if (straight) l.ways = 1;
    for (int i = 1; i < l.ways; ++i) if (!roll(l.full[size_t(i)], 1.0, i, s_.tail) || !roll(l.weak[size_t(i)], share, i, i == Look::kGone ? 0.0 : double(s_.tail))) return out;

    // ---- the cells it can reach
    const Pose2 rel = compose(inverse(pose.p), map.pose);                // the map's frame seen from the chair
    const double mc = std::cos(rel.heading), ms = std::sin(rel.heading);
    double lo[2] = {1e9, 1e9}, hi[2] = {-1e9, -1e9};
    for (int i = 0; i < 2 * l.ways; ++i)
        for (const Roll* r = i < l.ways ? &l.full[size_t(i)] : &l.weak[size_t(i - l.ways)]; r; r = nullptr)
        for (int k = r->now; k < r->n; ++k) {
            const At& a = r->p[k];
            const double ex = (kBox.front - kBox.rear) / 2, hx = (kBox.front + kBox.rear) / 2;
            const double dx = a.x + a.c * ex - rel.x, dy = a.y + a.s * ex - rel.y;
            const double cx = mc * dx + ms * dy, cy = -ms * dx + mc * dy; // the box's middle in the map
            const double c = std::fabs(a.c * mc + a.s * ms), s = std::fabs(a.s * mc - a.c * ms);
            const double wx = c * hx + s * kBox.left, wy = s * hx + c * kBox.left;
            lo[0] = std::min(lo[0], cx - wx); hi[0] = std::max(hi[0], cx + wx);
            lo[1] = std::min(lo[1], cy - wy); hi[1] = std::max(hi[1], cy + wy);
        }
    const double res = map.res;
    const long ix0 = std::lround(std::floor((lo[0] - map.x0) / res)) , ix1 = std::lround(std::ceil((hi[0] - map.x0) / res));
    const long iy0 = std::lround(std::floor((lo[1] - map.y0) / res)), iy1 = std::lround(std::ceil((hi[1] - map.y0) / res));
    if (ix1 - ix0 > 2000 || iy1 - iy0 > 2000) return out;
    const double set_to_map = (double(int64_t(map.t_ns - tracks.t_ns))) * 1e-9;
    const double oc = std::cos(pose.p.heading), os = std::sin(pose.p.heading);

    std::array<Person, 32> people;
    for (uint32_t i = 0; i < tracks.n; ++i) {                            // into the chair's frame
        const auto& t = tracks.t[i]; auto& p = people[i];
        const double dx = t.x - pose.p.x, dy = t.y - pose.p.y;
        p.x = oc * dx + os * dy; p.y = -os * dx + oc * dy; p.vx = oc * t.vx + os * t.vy; p.vy = -os * t.vx + oc * t.vy;
        p.pxx = oc * oc * t.p_xx + 2 * oc * os * t.p_xy + os * os * t.p_yy;
        p.pyy = os * os * t.p_xx - 2 * oc * os * t.p_xy + oc * oc * t.p_yy;
        p.pxy = (oc * oc - os * os) * t.p_xy + oc * os * (t.p_yy - t.p_xx);
        p.sv = t.sigma_v; p.r = t.radius; p.speed = std::hypot(p.vx, p.vy);
        p.why = t.kind == TrackKind::vehicle || t.kind == TrackKind::cyclist ? Reason::traffic : Reason::person;
    }
    // A cell in which somebody was seen is the track's, when one was there at that time; else it is a thing in the way.
    const auto tracked = [&](double x, double y, double seen) {          // seen: s from the set's time to the cell's look
        for (uint32_t i = 0; i < tracks.n; ++i) {
            const auto& p = people[i];
            const double dx = p.x + p.vx * seen - x, dy = p.y + p.vy * seen - y, r = p.r + res * 0.7072 + 0.1;
            if (dx * dx + dy * dy <= r * r) return true;
        }
        return false;
    };
    const auto each_cell = [&](auto&& f) {
        for (long iy = iy0; iy <= iy1; ++iy)
            for (long ix = ix0; ix <= ix1; ++ix) {
                Cls c = Cls::unknown; Use u = Use::unknown; bool seen = false; uint8_t a = 255;
                if (ix >= 0 && iy >= 0 && ix < long(map.nx) && iy < long(map.ny)) {
                    const size_t i = size_t(iy) * map.nx + size_t(ix);
                    a = map.age[i]; c = Cls(map.cls[i]); u = Use(map.use[i]); seen = a != 255;
                }
                if (seen && is_free(c, u)) continue;
                Square q = cell_of(c, u, seen);
                const double mx = map.x0 + ix * res, my = map.y0 + iy * res;
                q.x = rel.x + mc * mx - ms * my; q.y = rel.y + ms * mx + mc * my; q.h = res / 2; q.c = mc; q.s = ms;
                if (seen && c == Cls::person && tracked(q.x, q.y, set_to_map - a * 0.05)) continue;
                f(q);
            }
    };

    // ---- what the near-field sensors say
    const auto each_near = [&](auto&& f) {
        for (uint32_t i = 0; i < nears.n; ++i) {
            const Near& r = nears.r[i];
            const double old = age(r.t_ns);
            const bool placed = sane(r.x) && sane(r.y) && sane(r.yaw) && r.half_fov >= 0 && r.half_fov <= float(kPi);
            const bool silent = !r.ok || !placed || !(old <= num::pose_age_max) || !(r.range >= 0) || !sane(r.range) || !sane(r.drop);
            // where the sensor was when it looked, seen from the pose: at the speed measured
            const double dt = silent ? 0 : pose_age - old, turn = pose.w * dt;
            const Pose2 then{pose.v * dt * std::cos(turn / 2), pose.v * dt * std::sin(turn / 2), turn};
            const Pose2 at = compose(then, placed ? Pose2{r.x, r.y, r.yaw} : Pose2{});
            const double fov = placed ? r.half_fov : kPi;                // it does not even know where it sits: nothing is seen
            const auto arc = [&](double range, double h, Group g, Reason why, bool road) {
                const int n = 1 + int(std::ceil(2 * fov * range / (2 * h)));
                for (int k = 0; k < n; ++k) {
                    const double a = at.heading + (n == 1 ? 0.0 : -fov + 2 * fov * k / (n - 1));
                    f(Square{at.x + range * std::cos(a), at.y + range * std::sin(a), h, std::cos(a), std::sin(a), g, why, road});
                }
            };
            if (silent) { for (double d = 0.03; d < 3.6; d += 0.06) arc(d, 0.03, kSector, Reason::unknown_ground, false); continue; }
            if (r.kind == NearKind::thing && r.range > 0) arc(r.range, 0.02, kThing, Reason::thing, false);
            if (r.kind == NearKind::edge && r.range > 0 && !(std::fabs(r.drop) <= num::step_self)) arc(r.range, 0.02, kGround, Reason::step, true);
            if (r.kind == NearKind::touch && r.range > 0) f(Square{at.x, at.y, 0.01, std::cos(at.heading), std::sin(at.heading), kThing, Reason::thing, false});
        }
    };

    each_cell([&](const Square& q) { l.make_room(l.full[0], q); });
    each_near([&](const Square& q) { l.make_room(l.full[0], q); });
    static_assert(kGroups * 4 == std::tuple_size<decltype(Room::m)>::value, "a room for each");
    for (int i = 0; i < kGroups * 4; ++i) now_.m[size_t(i)] = float(l.have[i / 4][i % 4]);
    l.settle_room(most_.m.data(), v > 0 || pose.v > 0, v < 0 || pose.v < 0);
    const auto free = [&] { return l.hit.k == std::numeric_limits<int>::max(); };
    const Roll* met = &l.full[0];
    for (int way = 0; way < l.ways && free(); ++way) {
    const Roll& r = l.full[size_t(way)]; met = &r;
    const auto test = [&](const Square& q) { l.against(r, l.rect(q.g), q); };
    each_cell(test); each_near(test);

    // ---- the people. Somebody who would come so near to a chair that stands here, and sooner, is not met by driving.
    for (uint32_t i = 0; i < tracks.n; ++i) {
        const Person& p = people[i];
        const double t0 = set_age - pose_age;                            // the roll's clock starts at the pose
        const At& stand = r.p[r.now];
        const int last = std::min(r.n - 1, l.hit.k);
        // Nearer than person_stop already: then there is only going away from them, at every moment and from every place where
        // they are or may come to, or standing. No distance may shrink again that the way itself has made.
        // Nearer or not is asked of the place alone: what is not known of it is the same for both.
        Person sure = p; sure.pxx = sure.pxy = sure.pyy = sure.sv = 0;
        const auto at_place = [&](double f) { Person q = sure; q.vx = q.vy = 0; q.x = p.x + p.vx * f; q.y = p.y + p.vy * f; return q; };
        const auto apart_of = [&](const At& a, const Person& q) { return to_person(a, kHull, q, 0, 0, s_); };
        const bool near = to_person(stand, kHull, p, std::max(stand.t, -t0), t0, s_) < num::person_stop;
        if (near) {
            near_ = true;
            const double end = std::max(r.p[r.n - 1].t, -t0) + t0;
            const int places = 1 + std::min(24, int(p.speed * end / 0.05));
            bool nearer = false; int at = r.now;
            for (int i = 0; i <= places && !nearer; ++i) {
                const double f = end * i / places;
                const Person there = at_place(f);
                const double first = apart_of(stand, there); double was = first;
                for (int k = r.now + 1; k <= last && !nearer; ++k) {
                    const double d = apart_of(r.p[k], there);
                    nearer = d < was - 1e-4 || d < first + s_.clear * (r.p[k].way - r.p[r.now].way) - 1e-4; at = k;
                    was = std::max(was, d);
                    if (d > kFar) break;                                 // far enough: the other rule looks after that
                }
                if (first <= -p.r && i > 0) break;       // they would walk into it where it stands
            }
            if (nearer && at < l.hit.k) l.hit = {at, p.why, p.x + p.vx * std::max(0.0, set_age), p.y + p.vy * std::max(0.0, set_age)};
            if (nearer) continue;
        }
        for (int k = r.now; k <= last;) {
            const double t = std::max(r.p[k].t, -t0), gap = to_person(r.p[k], kAmong, p, t, t0, s_) - kWays;
            const double half = (k + 1 < r.n ? (r.p[k + 1].way - r.p[k].way) / 2 : 0) + kEven;
            if (gap <= half) {
                // Wherever they may be then, one place after the other: is the outline nearer to it than if the chair stood?
                bool nearer = false;
                Person there = p; there.vx = there.vy = 0;               // with what is not known of them, for the box
                const int places = 1 + std::min(150, int(p.speed * (t + t0) / 0.02));
                const double apart = p.speed * (t + t0) / places, between = apart * apart / (8 * std::max(0.1, double(p.r)));   // a round person between two places
                for (int i = 0; i <= places && !nearer; ++i) {
                    const double f = (t + t0) * i / places;
                    there.x = p.x + p.vx * f; there.y = p.y + p.vy * f;
                    const Person here = at_place(f); const double stands = apart_of(stand, here);
                    if (to_person(r.p[k], kAmong, there, t, t0, s_) <= half + between) nearer = apart_of(r.p[k], here) < stands - 1e-4;
                    // and the box comes to nobody whom it would not hold if the chair stood, though the outline gets away: the box reaches farther ahead than behind
                    if (!nearer) { const double then = to_person(r.p[k], kBox, here, 0, 0, s_), now = to_person(stand, kBox, here, 0, 0, s_); nearer = then <= half + between + kWays && now > -between - kWays && then < now - 1e-4; }
                    if (stands <= -p.r) break;                           // into the middle of a chair that stands nobody walks on; past it, touching, they do
                }
                if (nearer) {
                    if (k < l.hit.k) l.hit = {k, p.why, p.x + p.vx * std::max(0.0, set_age), p.y + p.vy * std::max(0.0, set_age)};
                    break;
                }
                ++k; continue;
            }
            const double closing = p.speed + s_.sure_speed * p.sv, room = gap - kStep / 2;
            int j = k + 1;
            while (j <= last && r.p[j].way - r.p[k].way + closing * (r.p[j].t - r.p[k].t) < room) ++j;
            k = j;
        }
    }
    }

    // ---- and should it brake with only a share of what is assumed, the hull still stays off the road
    for (int i = 0; i < l.ways && free(); ++i) {
        const Roll& r = l.weak[size_t(i)]; met = &r;
        const auto weak = [&](const Square& q) { if (q.road) l.against(r, kHull, q); };
        each_cell(weak); each_near(weak);
    }

    if (free()) { out.result = CheckResult::passed; out.reason = Reason::none; return out; }
    const At& a = met->p[met->now];
    const double dx = l.hit.x - a.x, dy = l.hit.y - a.y;
    out.reason = l.hit.why; out.x = float(a.c * dx + a.s * dy); out.y = float(-a.s * dx + a.c * dy);
    return out;
}

}  // namespace guard
