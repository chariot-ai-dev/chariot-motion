// nina_control — the vehicle controller as a plain C++17 library
// (CARLA-STACK.md section 5, principle 1: no Theia, no CARLA, no ROS type).
// The node is a thin shell that converts its messages to these structs.
//
// Frames: "map" = ENU (x east, y north, heading CCW from +x), poses at the
// REAR-AXLE centre (the trajectory contract of section 3).
#pragma once

#include <cstddef>
#include <vector>

#include "chair/numbers.hh"

namespace nina_control {

struct TrajPoint {
    double x = 0, y = 0, heading = 0, curvature = 0;
    double velocity = 0, acceleration = 0, t = 0;   // t = time_from_start, s
};

struct Trajectory {
    double stamp = 0;                 // s, sim time the plan starts from
    unsigned sequence = 0;
    std::vector<TrajPoint> points;

    // A trajectory is usable with >= 5 points and strictly increasing t.
    bool valid() const;
    // The point at absolute sim time `now` (linear in t; clamped to the ends).
    TrajPoint at_time(double now) const;
};

struct Pose { double x = 0, y = 0, heading = 0; };     // ENU, rear axle

// Projection of a pose onto the trajectory polyline.
struct Projection {
    std::size_t seg = 0;              // segment index (points[seg] .. [seg+1])
    double u = 0;                     // fraction along that segment
    double lateral = 0;               // signed distance, + = path to the LEFT of the pose
    double heading_err = 0;           // pose.heading - path heading, wrapped
    double s = 0;                     // arc length from points[0]
};
Projection project(const Trajectory& tr, const Pose& p);

// The point at arc length `s` along the polyline (clamped).
TrajPoint at_arc(const Trajectory& tr, double s);

// CARLA world (UE: y right, yaw degrees + clockwise) -> ENU, and the actor
// origin -> the rear axle (rear_offset = rear axle x in the actor frame, m).
Pose carla_to_enu_rear(double x, double y, double yaw_deg, double rear_offset);

double wrap_pi(double a);

// ---- lateral: pure pursuit (bring-up controller of section 5) -------------
struct PurePursuitParams {
    double wheelbase = 2.875;
    double lookahead_min = 3.0;       // m
    double lookahead_time = 0.8;      // s: Ld = max(min, time * v)
    double max_steer = 1.22;          // rad at the wheels
    double steer_rate = 1.5;          // rad/s
};
class PurePursuit {
public:
    explicit PurePursuit(PurePursuitParams p) : p_(p) {}
    // Front-wheel angle (rad, + left) for pose p at speed v; rate-limited
    // against the previous output over dt.
    double steer(const Trajectory& tr, const Pose& p, double v, double dt);
    double lookahead() const { return ld_; }
    const TrajPoint& goal() const { return goal_; }   // the target point of the last call
    double last() const { return last_; }               // the last output (held)
    // The UNICYCLE form (the wheelchair, chariot design/KINEMATIC-PLANT.md): the curvature (1/m, + left) of the
    // arc from p through the goal, 2 sin(alpha) / Ld; no wheelbase, no steer limit, no rate limit (the
    // UnicycleCommand limits the yaw rate). Holds the last value while the goal is nearer than 1 m (as steer).
    // The car's steer() is untouched (its numbers stay bit-identical).
    double curvature(const Trajectory& tr, const Pose& p, double v);
    double last_curvature() const { return last_k_; }
    void reset() { last_ = 0; last_k_ = 0; }
private:
    PurePursuitParams p_;
    double last_ = 0, ld_ = 0, last_k_ = 0;
    TrajPoint goal_;
};

// ---- the unicycle's path TRACKER (the wheelchair, output "unicycle", lateral "track"): a differential drive can follow
// the plan's own curvature, so no lookahead is needed (pure pursuit's lookahead cuts a corner of radius R by ~Ld^2/2R:
// 0.3 m at Ld 1.2 m, R 2.4 m, the M0-2 corner): kappa = the plan's curvature at the projection + preview_s of travel
// (the motor lag + the loop delay) + k_lat * e_lat + k_head * sin(e_head) (e_lat + = the path to the LEFT, e_head =
// path heading - pose heading). Along the arc the lateral error obeys e'' + k_head e' + k_lat e = 0: critically damped
// at k_head = 2 sqrt(k_lat). Clamped to +-k_max.
struct TrackParams {
    double k_lat = 2.0;               // 1/m^2
    double k_head = 2.8;              // 1/m
    double preview_s = 0.2;           // s
    double k_max = 3.0;               // 1/m
};
double track_curvature(const Trajectory& tr, const Pose& p, double v, const TrackParams& q);

// ---- the unicycle command (the wheelchair's body command v, w at base_link: what the real chair's GUIDED gets)
// From the longitudinal controller's acceleration and pure pursuit's curvature: the speed COMMAND integrates the
// (jerk-limited) acceleration, rate-limited to accel_max / decel_max, held within band of the measured speed
// (anti-windup), in [0, v_max] (forward plans; [-v_reverse_max, v_max] for a negative reference) and never RISING above
// v_lim (the plan's top speed: no overshoot past the cap after a cap release); then the
// curvature is kept by capping the SPEED where the yaw-rate limits would bind (|w| <= w_max, w_spin below
// v_spin, |v w| <= lat_accel), the cap approached at decel_max; w = v kappa, rate-limited to yaw_accel.
// The PROFILE's limits (what may be commanded with a person seated), not the plant's (chair_plant.json).
struct UnicycleParams {
    double v_max = chair::num::speed_max, v_reverse_max = chair::num::speed_back;   // m/s
    double w_max = chair::num::turn_max, w_spin = 0.8;          // rad/s: moving / turning in place (|v| < v_spin)
    double v_spin = 0.1;                       // m/s
    double yaw_accel = chair::num::turn_accel_max;                    // rad/s^2
    double lat_accel = 1.0;                    // m/s^2: |v w| <=
    double accel_max = chair::num::accel_max, decel_max = chair::num::decel_comfort;   // m/s^2, on the speed command
    double band = 0.3;                         // m/s: |v_cmd - v_measured| <= (anti-windup)
};
class UnicycleCommand {
public:
    explicit UnicycleCommand(UnicycleParams p) : p_(p) {}
    // a = the desired acceleration, kappa = the curvature, v = the measured speed, v_ref = the reference speed
    // v_lim: the most the command may RISE to (the plan's top speed; < 0: v_ref)
    void step(double a, double kappa, double v, double v_ref, double dt, double v_lim = -1.0);
    double v() const { return v_; }            // m/s, the body speed command
    double w() const { return w_; }            // rad/s, + left
    double v_cap() const { return cap_; }      // the curvature's speed cap of the last step (inf: none)
    void reset() { v_ = 0; w_ = 0; }
private:
    UnicycleParams p_;
    double v_ = 0, w_ = 0, cap_ = 0;
};

// ---- longitudinal: speed loop + feed-forward, limits, jerk limiter, stop ---
struct LongitudinalParams {
    double kv = 1.0;                  // 1/s, speed error -> acceleration
    double accel_max = 2.0;           // m/s^2, a car's
    double decel_max = 4.0;           // m/s^2, positive, a car's
    double jerk_max = 2.0;            // m/s^3, on the output
    double stop_speed = 0.3;          // m/s: with a stop target below this, hold
    double hold_decel = 3.0;          // m/s^2 held while stopped (the inverse model: a hold)
};
class LongitudinalController {
public:
    explicit LongitudinalController(LongitudinalParams p) : p_(p) {}
    // Desired acceleration for reference (v_ref, a_ref) at speed v; dt = the
    // control period. The jerk limiter acts on consecutive outputs.
    double accel(double v_ref, double a_ref, double v, double dt);
    double jerk() const { return jerk_; }        // of the last output, m/s^3
    void reset() { last_ = 0; jerk_ = 0; }
private:
    LongitudinalParams p_;
    double last_ = 0, jerk_ = 0;
};

// ---- the plant inversion (the "longitudinal path" of step 2, in the tick
// owner): desired acceleration -> throttle / brake through the identified
// model a = kt (throttle - t0), a = -kb brake, + an integral on the
// acceleration error (tools/longi_fit.py, config/vehicle_*.yaml).
struct InverseModelParams {
    double t0 = 0.23, kt = 9.5, ki = 0.3;
    // the brake side, from the brake step test (CARLA model3, 2026-11-13):
    // coasting decelerates by a_coast(v) = -(c0 + c1 v); the brake adds kb
    // per unit beyond that; below v_snap any brake snaps the car to a stop, so
    // there the model coasts and leaves the stop to the hold
    double kb = 2.9, c0 = 0.35, c1 = 0.37, v_snap = 1.0;
};
class InverseModel {
public:
    explicit InverseModel(InverseModelParams p) : p_(p) {}
    struct Pedals { double throttle = 0, brake = 0; };
    // a_des at speed v; a_meas = the acceleration measured over the last tick.
    // The integral runs only while the vehicle moves (v > 0.5 m/s): standing
    // still, a hold's unreachable deceleration would wind it up and the next
    // start would brake for ~1.5 s (seen as a start lag, 2026-11-13).
    Pedals pedals(double a_des, double a_meas, double v, double dt);
    void reset() { integ_ = 0; }
private:
    InverseModelParams p_;
    double integ_ = 0;
};

}  // namespace nina_control
