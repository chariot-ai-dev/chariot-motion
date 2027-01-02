// Plain asserts (no test framework needed): geometry, sampling, pure pursuit
// on a circle, the jerk limiter.
#include <cassert>
#include <cmath>
#include <cstdio>

#include "nina_control/nina_control.hh"

using namespace nina_control;

int main() {
    // a straight along +x at 10 m/s, 0.1 s apart
    Trajectory tr;
    tr.stamp = 100.0;
    for (int i = 0; i < 50; ++i)
        tr.points.push_back({1.0 * i, 0, 0, 0, 10, 0, 0.1 * i});
    assert(tr.valid());
    auto p = tr.at_time(100.25);
    assert(std::fabs(p.x - 2.5) < 1e-9 && std::fabs(p.t - 0.25) < 1e-9);
    // a pose 0.5 m to the right of the path (y = -0.5): path is to its LEFT
    auto pr = project(tr, {10.3, -0.5, 0});
    assert(std::fabs(pr.lateral - 0.5) < 1e-9 && std::fabs(pr.s - 10.3) < 1e-9);
    // pure pursuit steers left (+) toward it
    PurePursuit pp({});
    double d = pp.steer(tr, {10, -0.5, 0}, 10, 1.0);
    assert(d > 0);
    // CARLA -> ENU: yaw 90 deg (CARLA, clockwise) = heading -90 deg ENU (south)
    auto e = carla_to_enu_rear(10, 20, 90, -1.0);
    assert(std::fabs(e.heading + M_PI / 2) < 1e-9);
    assert(std::fabs(e.x - 10) < 1e-9 && std::fabs(e.y - (-20 + 1.0)) < 1e-9);
    // jerk limiter: a 2 m/s^2 demand ramps at <= jerk_max
    LongitudinalController lc({});
    double a1 = lc.accel(20, 0, 0, 0.05);
    assert(std::fabs(a1 - 0.1) < 1e-9 && std::fabs(lc.jerk() - 2.0) < 1e-9);
    // a stop trajectory ending at the ego (all points within 0.5 m): the steer
    // holds instead of running to the limit
    Trajectory stop;
    for (int i = 0; i < 10; ++i) stop.points.push_back({0.05 * i, 0, 0, 0, 0, 0, 0.1 * i});
    PurePursuit ps({});
    double hold = 0;
    for (int i = 0; i < 200; ++i) hold = ps.steer(stop, {0.3, -0.4, 0.0}, 0.0, 0.02);
    assert(std::fabs(hold) < 1e-9);
        // the stop hold engages at once (no creep): from +0.5 m/s^2 to -hold_decel
    LongitudinalController lh({});
    for (int i = 0; i < 50; ++i) lh.accel(5, 0.5, 4, 0.05);
    double ah = lh.accel(0.0, 0.0, 0.1, 0.05);
    assert(std::fabs(ah + 3.0) < 1e-9);
    // ---- the unicycle form (the wheelchair): pure pursuit's curvature on a circle of radius 2 = 0.5 (+ left)
    {
        Trajectory c;
        for (int i = 0; i < 200; ++i) {
            const double th = 0.02 * i;
            c.points.push_back({2.0 * std::sin(th), 2.0 - 2.0 * std::cos(th), th, 0.5, 1.0, 0, 0.04 * i});
        }
        PurePursuitParams q; q.lookahead_min = 1.2; q.lookahead_time = 1.0;
        PurePursuit pc(q);
        const double k = pc.curvature(c, {0, 0, 0}, 1.0);
        assert(std::fabs(k - 0.5) < 1e-3);
        // the tracker: on the circle = its curvature; 0.2 m outside (right of a left turn) -> tighter; heading
        // toward the path -> less
        TrackParams tq;
        const double kt = track_curvature(c, {0, 0, 0}, 1.0, tq);
        assert(std::fabs(kt - 0.5) < 0.05);   // the polyline: segment vs point heading ~0.01 rad
        assert(track_curvature(c, {0, -0.2, 0}, 1.0, tq) > 0.5 + 0.3);
        assert(track_curvature(c, {0, -0.2, 0.3}, 1.0, tq) < track_curvature(c, {0, -0.2, 0}, 1.0, tq));
        // a simulated unicycle on the circle from 0.3 m outside converges (the error dynamics are stable)
        {
            double x = 0, y = -0.3, h = 0;
            for (int i = 0; i < 400; ++i) {
                const double kk = track_curvature(c, {x, y, h}, 1.0, tq);
                x += std::cos(h) * 0.01; y += std::sin(h) * 0.01; h += kk * 0.01;
            }
            const auto pr = project(c, {x, y, h});
            assert(std::fabs(pr.lateral) < 0.02);
        }
        // a goal nearer than 1 m: held
        Trajectory st;
        for (int i = 0; i < 10; ++i) st.points.push_back({0.05 * i, 0, 0, 0, 0, 0, 0.1 * i});
        assert(std::fabs(pc.curvature(st, {0.3, -0.4, 0}, 0.0) - k) < 1e-12);
    }
    {
        const double dt = 0.02;
        UnicycleParams up; up.accel_max = 0.5; up.decel_max = 0.7; up.yaw_accel = 2.0;   // v_max 1.5, w_max 1.0, lat 1.0; what is tested is how they work, not what the chair has
        // straight: the speed command integrates the acceleration at <= accel_max, then holds v_max
        UnicycleCommand u(up);
        for (int i = 0; i < 100; ++i) u.step(2.0, 0.0, u.v(), 2.0, dt);   // the plant follows exactly
        assert(std::fabs(u.v() - 1.0) < 1e-9 && u.w() == 0.0);
        for (int i = 0; i < 100; ++i) u.step(2.0, 0.0, u.v(), 2.0, dt);
        assert(std::fabs(u.v() - 1.5) < 1e-9);
        // anti-windup: the plant standing still, the command stays within band
        UnicycleCommand uw(up);
        for (int i = 0; i < 100; ++i) uw.step(0.5, 0.0, 0.0, 1.0, dt);
        assert(std::fabs(uw.v() - 0.3) < 1e-9);
        // a tight corner (kappa 2, r 0.5 m): the speed is capped at w_max / kappa = 0.5, approached at decel_max,
        // the curvature kept (w = v kappa = 1.0), the yaw rate rate-limited on the way
        double wprev = u.w(), vprev = u.v();
        for (int i = 0; i < 200; ++i) {
            u.step(0.0, 2.0, u.v(), 1.5, dt);
            assert(u.w() - wprev <= up.yaw_accel * dt + 1e-12);
            assert(vprev - u.v() <= up.decel_max * dt + 1e-12);
            wprev = u.w(); vprev = u.v();
        }
        assert(std::fabs(u.v() - 0.5) < 1e-9 && std::fabs(u.w() - 1.0) < 1e-9 && std::fabs(u.v_cap() - 0.5) < 1e-9);
        // lateral acceleration: kappa 0.5 caps at sqrt(lat / kappa) = 1.414 (not w_max / kappa = 2), |v w| = 1.0
        UnicycleCommand ul(up);
        for (int i = 0; i < 400; ++i) ul.step(2.0, 0.5, ul.v(), 1.5, dt);
        assert(std::fabs(ul.v() - std::sqrt(2.0)) < 1e-9 && std::fabs(ul.v() * ul.w() - 1.0) < 1e-9);
        // a stop hold (-3 m/s^2): the command falls at decel_max and stops at 0 (no reverse on a forward plan)
        UnicycleCommand uh(up);
        for (int i = 0; i < 50; ++i) uh.step(0.5, 0.0, uh.v(), 1.0, dt);
        const double v0 = uh.v();
        uh.step(-3.0, 0.0, uh.v(), 0.0, dt);
        assert(std::fabs(v0 - uh.v() - up.decel_max * dt) < 1e-9);
        for (int i = 0; i < 100; ++i) uh.step(-3.0, 0.0, uh.v(), 0.0, dt);
        assert(uh.v() == 0.0);
        // turning in place (v 0): w_spin, and only with a curvature demand at speed: v kappa = 0 -> w 0
        assert(uh.w() == 0.0);
        // a cap release: the reference ramps 0.65 -> 0.95 while the plant lags 0.2 behind and the loop asks the max
        // acceleration: the command never goes above the reference (the 1.052 overshoot, M0-2 2026-11-22)
        UnicycleCommand ur(up);
        double vp = 0.65;
        for (int i = 0; i < 100; ++i) {
            const double vref = std::min(0.95, 0.65 + 0.01 * i);
            ur.step(0.5, 0.0, vp, vref, dt);
            assert(ur.v() <= vref + 1e-12);
            vp += (ur.v() - vp) * (dt / 0.15);   // the plant's lag
        }
        assert(vp <= 0.95 + 1e-9);
        // with a lead limit (the plan's speed ahead) the command may run ahead of the reference, never above the limit
        UnicycleCommand ul2(up);
        double vq = 0.65;
        for (int i = 0; i < 100; ++i) {
            const double vref = std::min(0.95, 0.65 + 0.01 * i), vlead = std::min(0.95, 0.65 + 0.01 * (i + 15));
            ul2.step(0.5, 0.0, vq, vref, dt, vlead);
            assert(ul2.v() <= std::max(vref, vlead) + 1e-12);
            vq += (ul2.v() - vq) * (dt / 0.15);
        }
        assert(vq <= 0.95 + 1e-9);
    }
        std::printf("nina_control_test: OK\n");
    return 0;
}
