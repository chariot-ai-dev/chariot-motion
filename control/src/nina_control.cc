#include "nina_control/nina_control.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace nina_control {

double wrap_pi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

bool Trajectory::valid() const {
    if (points.size() < 5) return false;
    for (std::size_t i = 1; i < points.size(); ++i)
        if (!(points[i].t > points[i - 1].t)) return false;
    return true;
}

static TrajPoint lerp(const TrajPoint& a, const TrajPoint& b, double u) {
    TrajPoint p;
    p.x = a.x + u * (b.x - a.x);
    p.y = a.y + u * (b.y - a.y);
    p.heading = a.heading + u * wrap_pi(b.heading - a.heading);
    p.curvature = a.curvature + u * (b.curvature - a.curvature);
    p.velocity = a.velocity + u * (b.velocity - a.velocity);
    p.acceleration = a.acceleration + u * (b.acceleration - a.acceleration);
    p.t = a.t + u * (b.t - a.t);
    return p;
}

TrajPoint Trajectory::at_time(double now) const {
    const double t = now - stamp;
    if (points.empty()) return {};
    if (t <= points.front().t) return points.front();
    if (t >= points.back().t) return points.back();
    auto it = std::upper_bound(points.begin(), points.end(), t,
                               [](double v, const TrajPoint& p) { return v < p.t; });
    const auto& b = *it;
    const auto& a = *(it - 1);
    return lerp(a, b, (t - a.t) / (b.t - a.t));
}

Projection project(const Trajectory& tr, const Pose& p) {
    Projection best;
    double best_d2 = 1e300, s_acc = 0;
    for (std::size_t i = 0; i + 1 < tr.points.size(); ++i) {
        const auto& a = tr.points[i];
        const auto& b = tr.points[i + 1];
        const double dx = b.x - a.x, dy = b.y - a.y, l2 = dx * dx + dy * dy;
        const double len = std::sqrt(l2);
        double u = l2 > 1e-12 ? ((p.x - a.x) * dx + (p.y - a.y) * dy) / l2 : 0;
        u = std::max(0.0, std::min(1.0, u));
        const double qx = a.x + u * dx, qy = a.y + u * dy;
        const double d2 = (p.x - qx) * (p.x - qx) + (p.y - qy) * (p.y - qy);
        if (d2 < best_d2) {
            best_d2 = d2;
            best.seg = i;
            best.u = u;
            const double h = len > 1e-9 ? std::atan2(dy, dx) : a.heading;
            // + when the path lies to the LEFT of the vehicle's position
            // relative to the path direction: cross(dir, pose - q) < 0
            const double cross = (len > 1e-9 ? (dx * (p.y - qy) - dy * (p.x - qx)) / len : 0);
            best.lateral = -cross;
            best.heading_err = wrap_pi(p.heading - h);
            best.s = s_acc + u * len;
        }
        s_acc += len;
    }
    return best;
}

TrajPoint at_arc(const Trajectory& tr, double s) {
    if (tr.points.empty()) return {};
    double acc = 0;
    for (std::size_t i = 0; i + 1 < tr.points.size(); ++i) {
        const auto& a = tr.points[i];
        const auto& b = tr.points[i + 1];
        const double len = std::hypot(b.x - a.x, b.y - a.y);
        if (acc + len >= s && len > 1e-9) return lerp(a, b, (s - acc) / len);
        acc += len;
    }
    return tr.points.back();
}

Pose carla_to_enu_rear(double x, double y, double yaw_deg, double rear_offset) {
    Pose p;
    p.heading = wrap_pi(-yaw_deg * M_PI / 180.0);
    p.x = x + rear_offset * std::cos(p.heading);
    p.y = -y + rear_offset * std::sin(p.heading);
    return p;
}

double PurePursuit::steer(const Trajectory& tr, const Pose& p, double v, double dt) {
    ld_ = std::max(p_.lookahead_min, p_.lookahead_time * std::fabs(v));
    const auto pr = project(tr, p);
    const auto g = at_arc(tr, pr.s + ld_);
    goal_ = g;
    // the goal in the vehicle frame
    const double dx = g.x - p.x, dy = g.y - p.y;
    const double alpha = wrap_pi(std::atan2(dy, dx) - p.heading);
    const double ld = std::hypot(dx, dy);
    // a target closer than 1 m (the path ends at a stop under the ego, or
    // behind it) gives no direction: hold the last steer (seen: 66 deg at
    // standstill behind a parked car, 2026-11-13)
    if (ld < 1.0) return last_;
    double d = std::atan2(2.0 * p_.wheelbase * std::sin(alpha), ld);
    d = std::max(-p_.max_steer, std::min(p_.max_steer, d));
    const double dmax = p_.steer_rate * dt;
    d = std::max(last_ - dmax, std::min(last_ + dmax, d));
    last_ = d;
    return d;
}

double PurePursuit::curvature(const Trajectory& tr, const Pose& p, double v) {
    ld_ = std::max(p_.lookahead_min, p_.lookahead_time * std::fabs(v));
    const auto pr = project(tr, p);
    const auto g = at_arc(tr, pr.s + ld_);
    goal_ = g;
    const double dx = g.x - p.x, dy = g.y - p.y;
    const double alpha = wrap_pi(std::atan2(dy, dx) - p.heading);
    const double ld = std::hypot(dx, dy);
    if (ld < 1.0) return last_k_;              // no direction (as steer)
    last_k_ = 2.0 * std::sin(alpha) / ld;
    return last_k_;
}

double track_curvature(const Trajectory& tr, const Pose& p, double v, const TrackParams& q) {
    const auto pr = project(tr, p);
    const auto ref = at_arc(tr, pr.s + std::max(0.0, v) * q.preview_s);
    const double k = ref.curvature + q.k_lat * pr.lateral + q.k_head * std::sin(-pr.heading_err);
    return std::max(-q.k_max, std::min(q.k_max, k));
}

void UnicycleCommand::step(double a, double kappa, double v, double v_ref, double dt, double v_lim) {
    const double lo = v_ref < 0 ? -p_.v_reverse_max : 0.0;
    // the speed command: the acceleration integrated, rate-limited
    a = std::max(-p_.decel_max, std::min(p_.accel_max, a));
    double vc = v_ + a * dt;
    vc = std::max(v - p_.band, std::min(v + p_.band, vc));
    vc = std::max(lo, std::min(p_.v_max, vc));
    // never above the plan's reference (M0-2 2026-11-22: after a cap released, the speed loop's error term integrated the
    // command to 1.06 over a 0.95 reference, the plant followed to 1.052 > the cap + 5 %); the plant's lag + slew then
    // cannot overshoot it
    const double cap_ref = v_lim >= 0 ? std::max(v_ref, v_lim) : v_ref;
    if (v_ref >= 0 && vc > cap_ref) vc = std::max(cap_ref, std::min(vc, v_));   // may not RISE above it; coming down keeps decel_max
    // the curvature kept: the speed at which the yaw-rate limits bind
    const double k = std::fabs(kappa);
    cap_ = std::numeric_limits<double>::infinity();
    if (k > 1e-6) cap_ = std::min(p_.w_max / k, std::sqrt(p_.lat_accel / k));
    if (std::fabs(vc) > cap_) {
        const double t = std::copysign(cap_, vc);
        vc = vc > 0 ? std::max(t, std::min(vc, v_ - p_.decel_max * dt)) : std::min(t, std::max(vc, v_ + p_.decel_max * dt));
    }
    v_ = vc;
    // the yaw rate: w = v kappa within the limits (moving / in place), rate-limited
    const double wl = std::fabs(vc) < p_.v_spin ? p_.w_spin : std::min(p_.w_max, p_.lat_accel / std::fabs(vc));
    double w = std::max(-wl, std::min(wl, vc * kappa));
    const double dw = p_.yaw_accel * dt;
    w_ = std::max(w_ - dw, std::min(w_ + dw, w));
}

double LongitudinalController::accel(double v_ref, double a_ref, double v, double dt) {
    double a;
    if (v_ref < 0.01 && v < p_.stop_speed) {
        // stop target reached: hold AT ONCE, past the jerk limiter (a ramp from
        // a positive command lets the inverse model throttle and the car creep
        // on past the planned stop: +0.3 m on CARLA, 2026-11-13)
        a = -p_.hold_decel;
        jerk_ = (a - last_) / dt;
        last_ = a;
        return a;
    } else {
        a = a_ref + p_.kv * (v_ref - v);
        a = std::max(-p_.decel_max, std::min(p_.accel_max, a));
        // a standing start: release the stop hold at once (the jerk limit is
        // about the ride; standing, the hold is only brake pressure)
        if (v < p_.stop_speed && last_ < 0 && a > last_) last_ = 0;
    }
    const double da = p_.jerk_max * dt;          // the jerk limiter
    a = std::max(last_ - da, std::min(last_ + da, a));
    jerk_ = (a - last_) / dt;
    last_ = a;
    return a;
}

InverseModel::Pedals InverseModel::pedals(double a_des, double a_meas, double v, double dt) {
    if (std::fabs(v) > 0.5)
        integ_ = std::max(-1.0, std::min(1.0, integ_ + p_.ki * (a_des - a_meas) * dt));
    else if (a_des > 0)
        integ_ = std::max(0.0, integ_);       // a start never begins braking
    const double a_coast = -(p_.c0 + p_.c1 * std::fabs(v));   // zero pedals
    double pedal;
    if (a_des >= 0) pedal = p_.t0 + a_des / p_.kt;                     // throttle
    else if (a_des >= a_coast) pedal = p_.t0 * (a_des - a_coast) / -a_coast;   // part throttle
    else pedal = (a_des - a_coast) / p_.kb;                            // brake beyond the drag
    pedal += integ_;
    Pedals out;
    out.throttle = std::max(0.0, std::min(1.0, pedal));
    out.brake = std::max(0.0, std::min(1.0, -pedal));
    if (std::fabs(v) < p_.v_snap && a_des > -2.9) out.brake = 0;    // no snap: coast
    if (std::fabs(v) < p_.v_snap && a_des <= -2.9) out.brake = 1;   // the hold (-3.0): stop now
    return out;
}

}  // namespace nina_control
