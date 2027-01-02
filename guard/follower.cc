#include "guard/follower.hh"

#include <algorithm>
#include <cmath>

namespace guard {
namespace num = chair::num;

namespace {
bool sane(const chair::PlanPoint& p) {
    return std::isfinite(p.t) && std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.heading) && std::isfinite(p.v) && std::isfinite(p.w);
}
// Usable: at least two points, all numbers, the time rising.
bool sane(const chair::PlanPoint* p, uint32_t n, uint32_t most) {
    if (n < 2 || n > most) return false;
    for (uint32_t i = 0; i < n; ++i)
        if (!sane(p[i]) || (i && !(p[i].t > p[i - 1].t))) return false;
    return true;
}
struct Ref { double x, y, heading, v, w, left; };                        // left: m of way from here to its end
// Where the plan is at t. Between two points heading and speed go evenly; after the last one it stands there.
Ref at(const chair::PlanPoint* p, uint32_t n, double t) {
    uint32_t i = 0;
    while (i + 2 < n && p[i + 1].t < t) ++i;
    const auto &a = p[i], &b = p[i + 1];
    const double f = std::clamp((t - a.t) / (b.t - a.t), 0.0, 1.0);
    Ref r{a.x + f * (b.x - a.x), a.y + f * (b.y - a.y), a.heading + f * chair::wrap(b.heading - a.heading), a.v + f * (b.v - a.v), a.w + f * (b.w - a.w), 0};
    r.left = (1 - f) * std::hypot(b.x - a.x, b.y - a.y);
    for (uint32_t k = i + 1; k + 1 < n; ++k) r.left += std::hypot(p[k + 1].x - p[k].x, p[k + 1].y - p[k].y);
    if (t >= p[n - 1].t) r.v = r.w = 0;
    return r;
}
constexpr double kFarOff = 0.3;             // m/s: farther from the last command the measured speed is not believed
double near_to(double a, double b, double most) { return a + std::clamp(b - a, -most, most); }
}  // namespace

bool Follower::step(uint64_t now_ns, const chair::PoseAt& pose, const chair::Plan& plan, float& v, float& w) {
    double dt = s_.period;
    if (last_ns_ && now_ns > last_ns_) dt = std::min(double(now_ns - last_ns_) * 1e-9, 0.1);
    last_ns_ = now_ns;
    const auto next = [&](double gv, double down) {                       // the speed of this step on the way to gv
        gv = std::clamp(gv, -num::speed_max, num::speed_max);
        const bool slower = std::fabs(gv) < std::fabs(v_) || gv * v_ < 0;
        return near_to(v_, gv, (slower ? down : num::accel_max) * dt);
    };
    const auto rates = [&](double gv, double gw, double down) {
        gw = std::clamp(gw, -num::turn_max, num::turn_max);
        v_ = float(next(gv, down));
        w_ = float(near_to(w_, gw, num::turn_accel_max * dt));
        v = v_; w = w_;
    };
    const auto age = [&](uint64_t t) { return !t || t > now_ns + 20000000ull ? 1e9 : t > now_ns ? 0.0 : double(now_ns - t) * 1e-9; };
    const double pose_age = age(pose.t_ns), plan_age = age(plan.t_ns);
    const bool placed = pose_age <= num::pose_age_max && std::isfinite(pose.p.x) && std::isfinite(pose.p.y) && std::isfinite(pose.p.heading) &&
                        std::isfinite(pose.v) && std::isfinite(pose.w);
    const bool known = placed && plan.t_ns && plan.epoch == pose.epoch && plan_age < 1e8;
    const bool way = known && plan.result == chair::PlanResult::good && plan_age <= num::plan_age_max &&
                     !(has_refused_ && plan.seq == refused_) && sane(plan.way.data(), plan.n_way, uint32_t(plan.way.size()));
    why_ = way ? chair::Reason::none : chair::Reason::fault;
    // A stop begins from the speed the chair has, not from the last command: while it gets faster that one is above its speed, and lowering it step by step left
    // the chair getting faster for a while yet. And so far below it as makes the wheels, which run behind, slow down by decel_sure. The turn goes with it: the same
    // bend. Only ever down, never below 0. A measured speed far from the command is not believed: one step more than else, no further.
    const auto brakes = [&](double to) {
        if (!placed || v_ == 0) return;
        const double dir = v_ < 0 ? -1 : 1, has = dir * pose.v, was = dir * v_;
        // its speed when this takes effect: until then it still follows the last command upwards
        const double then = coming_ ? std::min(has, was) : has + std::clamp(was - has, 0.0, num::accel_max * (pose_age + num::brake_delay));
        double from = std::max({0.0, dir * to, then - num::decel_sure * s_.lag});
        if (std::fabs(has - was) > kFarOff) from = std::max(from, was - num::decel_sure * dt);
        if (from >= was) return;
        w_ = float(w_ * from / was); v_ = float(dir * from);
    };
    // A way to stop is over after a few seconds; then it says "stand here", and so does its end.
    const bool stop = !way && known && sane(plan.stop.data(), plan.n_stop, uint32_t(plan.stop.size()));
    if (!way && !stop) { brakes(0); coming_ = false; rates(0, 0, num::decel_sure); return false; }

    const chair::PlanPoint* p = way ? plan.way.data() : plan.stop.data();
    const uint32_t n = way ? plan.n_way : plan.n_stop;
    // Compared is where the chair will be when this command takes effect with where the plan is then.
    const double ahead = pose_age + num::brake_delay + s_.lag;
    const double turn = pose.w * ahead, mid = pose.p.heading + turn / 2;
    const double x = pose.p.x + pose.v * ahead * std::cos(mid), y = pose.p.y + pose.v * ahead * std::sin(mid), h = pose.p.heading + turn;
    const Ref r = at(p, n, plan_age + num::brake_delay + s_.lag);
    const double c = std::cos(r.heading), s = std::sin(r.heading), dx = r.x - x, dy = r.y - y;
    const double along = c * dx + s * dy, across = -s * dx + c * dy, off = chair::wrap(r.heading - h);
    const bool back = r.v < 0 || (r.v == 0 && plan.n_way && v_ < 0);
    double gv = r.v * std::cos(off) + s_.k_along * along;
    // Never on past the end: from here it can still stop there, at the comfortable rate.
    const double dir = back ? -1 : 1, left = std::max(0.0, r.left + dir * along - s_.near);
    const double most = std::min({std::sqrt(2 * num::decel_comfort * left), s_.k_end * left, num::speed_max});
    gv = dir * std::clamp(dir * gv, 0.0, most);
    if (std::fabs(r.v) < 1e-3 && std::fabs(gv) < 0.02) gv = 0;             // it is there: a true zero, or it never stands
    // On a way to stop it is never faster than that way asks, whatever it is behind.
    if (stop) { gv = dir * std::min(dir * gv, std::fabs(r.v)); brakes(gv); }
    coming_ = false;
    double gw = 0;
    if (std::fabs(gv) > 1e-3) gw = r.w + std::fabs(gv) * (dir * s_.k_across * across * (std::fabs(off) < 1e-6 ? 1 : std::sin(off) / off) + s_.k_heading * std::sin(off));
    else if (std::fabs(r.v) < 1e-3 && r.w != 0) gw = r.w + 1.5 * off;    // it turns where it stands
    // The plan's turn belongs to the plan's speed. A chair that is slower than that, because the last command was cut, turns by as much less: what it keeps is
    // the way's bend. With the turn of a faster chair it would bend more than planned, the next plan would begin from that bend, and it would go round in a circle.
    const double has = std::fabs(next(gv, num::decel_sure)), asks = std::fabs(r.v);
    if (way && asks > 0.05 && has < asks) gw -= r.w * (1 - has / asks);
    rates(gv, gw, num::decel_sure);
    // the way's curve stays what it is when the turn cannot be had: then slower, not wider
    if (std::fabs(gw) > num::turn_max && std::fabs(v_) > 1e-3) { v_ = float(near_to(v_, gv * num::turn_max / std::fabs(gw), num::decel_sure * dt)); v = v_; }
    return way;
}

}  // namespace guard
