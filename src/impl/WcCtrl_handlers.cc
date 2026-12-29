// WcCtrl: trajectory tracking: Trajectory + EgoState ->
// a proposal (v, omega) for the arbiter. It never actuates.
#include "lib/WcCtrl.hh"

#include <cmath>

#include "ParamsConfig.hh"
#include "impl/wc_util.hh"

namespace ara::wc {

void WcCtrl::init(WcCtrlState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    ::wc::WcControlParams p;
    p.wheelbase = cfg.f64("wheelbase", p.wheelbase);
    p.lookahead_min = cfg.f64("lookahead_min", p.lookahead_min);
    p.lookahead_time = cfg.f64("lookahead_time", p.lookahead_time);
    p.max_steer = cfg.f64("max_steer", p.max_steer);
    p.steer_rate = cfg.f64("steer_rate", p.steer_rate);
    p.v_max = cfg.f64("v_max", p.v_max);
    p.comfort_decel = cfg.f64("comfort_decel", p.comfort_decel);
    s.wheelbase = p.wheelbase;
    s.ctl = std::make_unique<::wc::WcControl>(p);
    pg_join<EgoState>();
    pg_join<Trajectory>();
}

void WcCtrl::handle_info(const char*, WcCtrlState&) {}

void WcCtrl::handle_cast(const Trajectory& t, WcCtrlState& s) {
    ::nina_control::Trajectory tr;
    tr.stamp = t.stamp_ns * 1e-9; tr.sequence = t.sequence;
    for (pb_size_t i = 0; i < t.points_count; ++i) {
        const auto& p = t.points[i];
        tr.points.push_back({p.x, p.y, p.heading, p.curvature, p.velocity, p.acceleration, p.time_from_start});
    }
    if (!s.ctl->set_trajectory(tr))
        std::fprintf(stderr, "[%s] trajectory %u rejected (%u points)\n", kNodeName, t.sequence, unsigned(t.points_count));
}

void WcCtrl::handle_cast(const EgoState& st, WcCtrlState& s) {
    const double now = st.sim_ns * 1e-9;
    const ::wc::WcControlOut o = s.ctl->step({st.x, st.y, st.heading}, st.speed, now);
    if (!o.valid) return;
    WcProposal p{};
    p.ts_ms = mono_ms(); p.seq = ++s.seq;
    p.v = float(o.speed);
    p.omega = float(o.speed * std::tan(o.steer) / s.wheelbase);
    p.traj_seq = o.sequence; p.stale = uint32_t(o.stale);
    broadcast_prop_out_prop(p);
    ControlDiagnostics d{};
    d.run = st.run; d.tick = st.tick; d.frame = st.frame; d.sim_ns = st.sim_ns;
    d.x = st.x; d.y = st.y; d.heading = st.heading; d.v = st.speed;
    d.v_ref = float(o.v_ref); d.a_ref = 0; d.a_cmd = 0; d.jerk_cmd = 0;
    d.steer = float(o.steer); d.lat_err = float(o.lat_err); d.head_err = float(o.head_err);
    d.speed_err = float(st.speed - o.speed); d.lookahead = float(o.lookahead);
    d.traj_sequence = o.sequence; d.stale = uint32_t(o.stale);
    broadcast_diag_out_diag(d);
}

}  // namespace ara::wc
