// wc_core_test: the trajectory generator, the tracking controller in a closed loop with a unicycle
// model of the chair (first-order speed and yaw-rate lags, as ArduRover's loops give), and the arbiter.
#include <vector>

#include "test/check.hh"
#include "wc/wc_core.hh"

using namespace wc;
using mav::Drive; using mav::Ev; using mav::Link;

namespace {

struct LoopResult { double max_lat = 0, end_x = 0, end_y = 0, end_h = 0, end_v = 0, max_v = 0, t = 0, s = 0; bool done = false; };

// TrajGen (10 Hz) -> WcControl (25 Hz) -> unicycle. `drop_after`: the planner dies at that time.
LoopResult run_loop(TrajGenParams tp, nc::Pose start, double seconds, double drop_after = 1e9,
                    double lat_offset = 0, double tau_v = 0.3, double tau_w = 0.15) {
    TrajGen gen(tp);
    WcControlParams cp; WcControl ctl(cp);
    nc::Pose anchor = start;
    gen.anchor(anchor);
    nc::Pose p = start;
    p.x += -lat_offset * std::sin(start.heading); p.y += lat_offset * std::cos(start.heading);
    double v = 0, w = 0, t = 100.0, next_plan = 0; unsigned seq = 0;
    LoopResult r;
    const double dt = 0.04;
    for (double end = t + seconds; t < end; t += dt) {
        gen.advance(p.x, p.y);
        if (t >= next_plan && t - 100.0 < drop_after) { ctl.set_trajectory(gen.plan(t, ++seq)); next_plan = t + 0.1; }
        const WcControlOut o = ctl.step(p, v, t);
        const double v_cmd = o.valid ? o.speed : 0, w_cmd = o.valid ? o.speed * std::tan(o.steer) / cp.wheelbase : 0;
        v += (v_cmd - v) * dt / tau_v; w += (w_cmd - w) * dt / tau_w;
        p.x += v * std::cos(p.heading) * dt; p.y += v * std::sin(p.heading) * dt; p.heading = nc::wrap_pi(p.heading + w * dt);
        if (t - 100.0 > 1.0) r.max_lat = std::max(r.max_lat, std::fabs(o.lat_err));
        r.max_v = std::max(r.max_v, v);
    }
    r.end_x = p.x; r.end_y = p.y; r.end_h = p.heading; r.end_v = v; r.t = t; r.s = gen.s_ego(); r.done = gen.done();
    return r;
}

}  // namespace

TEST(trajgen_contract) {
    TrajGenParams tp; tp.profile = "straight"; tp.v_cruise = 0.8; tp.s_stop = 10;
    TrajGen g(tp); g.anchor({1, 2, M_PI / 2});
    auto tr = g.plan(50.0, 7);
    CHECK(tr.valid()); CHECK_EQ(tr.points.size(), size_t(61)); CHECK_EQ(tr.sequence, 7u);
    CHECK_NEAR(tr.stamp, 50.0, 1e-12);
    CHECK_NEAR(tr.points[0].x, 1, 1e-9); CHECK_NEAR(tr.points[0].y, 2, 1e-9);
    for (size_t i = 1; i < tr.points.size(); ++i) {
        CHECK(tr.points[i].t > tr.points[i - 1].t);
        CHECK_NEAR(tr.points[i].x, 1, 1e-9);                 // heading north: x constant
        CHECK(tr.points[i].y >= tr.points[i - 1].y);
        CHECK(tr.points[i].velocity <= 0.8 + 1e-9);
    }
    CHECK(tr.points[5].velocity > tr.points[0].velocity);    // speeding up from rest
}

TEST(trajgen_stops_at_s_stop_and_stays_valid_there) {
    TrajGenParams tp; tp.profile = "stop"; tp.v_cruise = 0.8; tp.s_stop = 3;
    TrajGen g(tp); g.anchor({0, 0, 0});
    CHECK_NEAR(g.vel_at(3.0), 0, 1e-9); CHECK(g.vel_at(2.9) < 0.4); CHECK_NEAR(g.vel_at(1.5), 0.8, 1e-9);
    for (double x = 0; x <= 3.2; x += 0.1) g.advance(x, 0);
    CHECK(g.done());
    auto tr = g.plan(1.0, 1);
    CHECK(tr.valid());                                       // strictly increasing time although standing
    for (auto& p : tr.points) { CHECK(p.x <= 3.0 + 1e-9); CHECK_NEAR(p.velocity, 0, 0.05); }
}

TEST(trajgen_circle_and_eight_geometry) {
    TrajGenParams tp; tp.profile = "circle"; tp.radius = 2; tp.s_stop = 100;
    TrajGen g(tp); g.anchor({0, 0, 0});
    auto q = g.path_at(M_PI * 2);                            // half a turn to the left: (0, 4), heading pi
    CHECK_NEAR(q.x, 0, 1e-9); CHECK_NEAR(q.y, 4, 1e-9); CHECK_NEAR(q.k, 0.5, 1e-12);
    tp.radius = -2; TrajGen r(tp); r.anchor({0, 0, 0});
    CHECK_NEAR(r.path_at(M_PI * 2).y, -4, 1e-9);             // right
    tp.profile = "eight"; tp.radius = 2; TrajGen e(tp); e.anchor({0, 0, 0});
    const double C = 4 * M_PI;
    CHECK_NEAR(e.path_at(C / 2).y, 4, 1e-9); CHECK_NEAR(e.path_at(C + C / 2).y, -4, 1e-9);
    CHECK_NEAR(e.path_at(C).x, 0, 1e-9); CHECK_NEAR(e.path_at(2 * C - 1e-9).y, 0, 1e-6);
}

TEST(trajgen_advance_never_goes_back_and_passes_the_crossing) {
    TrajGenParams tp; tp.profile = "eight"; tp.radius = 2; tp.s_stop = 1000;
    TrajGen g(tp); g.anchor({0, 0, 0});
    double last = 0;
    for (double s = 0; s < 30; s += 0.1) {
        auto q = g.path_at(s);
        const double a = g.advance(q.x, q.y);
        CHECK(a >= last - 1e-9); CHECK_NEAR(a, s, 0.05);
        last = a;
    }
}

TEST(loop_straight_reaches_the_stop) {
    TrajGenParams tp; tp.profile = "straight"; tp.v_cruise = 0.8; tp.s_stop = 8;
    auto r = run_loop(tp, {5, -3, 0.7}, 25);
    CHECK(r.done); CHECK(r.max_lat < 0.05); CHECK(std::fabs(r.end_v) < 0.03);
    CHECK_NEAR(std::hypot(r.end_x - 5, r.end_y + 3), 8, 0.25);
    CHECK(r.max_v <= 0.85);
}

TEST(loop_recovers_from_a_lateral_offset) {
    TrajGenParams tp; tp.profile = "straight"; tp.v_cruise = 0.8; tp.s_stop = 12;
    auto r = run_loop(tp, {0, 0, 0}, 30, 1e9, 0.5);
    CHECK(r.done); CHECK(std::fabs(r.end_y) < 0.05); CHECK(std::fabs(nc::wrap_pi(r.end_h)) < 0.05);
}

TEST(loop_circle_tracks_within_a_few_centimetres) {
    TrajGenParams tp; tp.profile = "circle"; tp.radius = 3; tp.v_cruise = 0.8; tp.s_stop = 2 * M_PI * 3;
    auto r = run_loop(tp, {0, 0, 0}, 40);
    CHECK(r.done); CHECK(r.max_lat < 0.15);
    CHECK(std::hypot(r.end_x, r.end_y) < 0.4);               // a full circle ends where it began
    TrajGenParams tr = tp; tr.radius = -3;
    auto q = run_loop(tr, {0, 0, 0}, 40);
    CHECK(q.done); CHECK(q.max_lat < 0.15);
}

TEST(loop_eight) {
    TrajGenParams tp; tp.profile = "eight"; tp.radius = 2.5; tp.v_cruise = 0.7; tp.s_stop = 4 * M_PI * 2.5;
    auto r = run_loop(tp, {1, 1, -1.0}, 70);
    CHECK(r.done); CHECK(r.max_lat < 0.2); CHECK(std::hypot(r.end_x - 1, r.end_y - 1) < 0.5);
}

TEST(loop_planner_dies_the_chair_stops_within_the_stale_rules) {
    TrajGenParams tp; tp.profile = "straight"; tp.v_cruise = 0.8; tp.s_stop = 50;
    auto a = run_loop(tp, {0, 0, 0}, 6.0, 5.0);              // 1 s after the last trajectory
    auto b = run_loop(tp, {0, 0, 0}, 8.0, 5.0);
    CHECK(a.end_v < 0.75);                                   // slowing after 300 ms
    CHECK(std::fabs(b.end_v) < 0.02);                        // standing after the hard limit
    CHECK(b.end_x < 0.8 * 5.0 + 1.5);                        // within ~1.5 m of where it was
}

TEST(control_rejects_bad_trajectories_and_keeps_the_old) {
    WcControl c({});
    nc::Trajectory bad; bad.points = {{0, 0, 0, 0, 1, 0, 0}, {1, 0, 0, 0, 1, 0, 0.1}};
    CHECK(!c.set_trajectory(bad)); CHECK(!c.have()); CHECK(!c.step({0, 0, 0}, 0, 1).valid);
    TrajGenParams tp; tp.profile = "straight"; TrajGen g(tp); g.anchor({0, 0, 0});
    CHECK(c.set_trajectory(g.plan(10, 1)));
    nc::Trajectory nonmono = g.plan(10.1, 2); nonmono.points[3].t = nonmono.points[2].t;
    CHECK(!c.set_trajectory(nonmono)); CHECK_EQ(c.rejected(), 2u);
    CHECK_EQ(c.step({0, 0, 0}, 0, 10.1).sequence, 1u);
}

TEST(control_never_exceeds_v_max_and_refuses_a_future_stamp) {
    WcControlParams cp; cp.v_max = 0.5; WcControl c(cp);
    TrajGenParams tp; tp.profile = "straight"; tp.v_cruise = 3.0; tp.accel = 5; tp.s_stop = 100; TrajGen g(tp); g.anchor({0, 0, 0});
    g.advance(1.4, 0); g.advance(2.8, 0); g.advance(4.0, 0);
    c.set_trajectory(g.plan(10, 1));
    auto o = c.step({4, 0, 0}, 0.5, 10.05);
    CHECK(o.valid); CHECK(o.speed <= 0.5 + 1e-9); CHECK(o.speed > 0.4);
    WcControl d(cp); d.set_trajectory(g.plan(1000, 1));      // stamped far in the future
    CHECK_NEAR(d.step({4, 0, 0}, 0.5, 10.0).speed, 0, 1e-12);
}

// ---- the arbiter ---------------------------------------------------------------------------------
namespace {
struct A {
    Arbiter a; uint64_t now = 1000; std::vector<MavAct> sent;
    uint32_t rmode = mav::MANUAL; bool armed = false, ekf = true;
    Link link = Link::UP; Drive drive = Drive::IDLE; bool health = true;
    mav::Brake brake = mav::Brake::UNKNOWN;
    bool obey = true;                 // the connector + autopilot do what is asked
    void run(uint64_t ms) {
        for (uint64_t end = now + ms; now < end; now += 20) {
            if (health && now % 500 < 20) a.on_health(link, drive, now);
            a.on_state(rmode, armed, ekf, now, brake);
            a.tick(now);
            MavAct x;
            while (a.next_action(&x)) {
                sent.push_back(x);
                if (!obey) continue;
                switch (x) {
                    case MavAct::SET_HOLD: rmode = mav::HOLD; break;
                    case MavAct::ARM: armed = true; break;
                    case MavAct::DISARM: armed = false; break;
                    case MavAct::ENGAGE: rmode = mav::GUIDED; drive = Drive::ACTIVE; break;
                    case MavAct::DISENGAGE: if (drive != Drive::YIELDED) { rmode = mav::HOLD; drive = Drive::IDLE; } break;
                    case MavAct::ESTOP: rmode = mav::HOLD; armed = false; drive = Drive::ESTOP; break;
                    case MavAct::RELEASE: drive = Drive::IDLE; break;
                }
                a.on_health(link, drive, now);
            }
        }
    }
    int count(MavAct x) const { int c = 0; for (auto s : sent) c += s == x; return c; }
    void auto_mode() { run(600); CHECK(a.request(Req::ENGAGE, now).empty()); run(1000); CHECK(a.mode() == Mode::AUTO); }
};
}  // namespace

TEST(arbiter_boots_manual_gate_closed) {
    A x; x.run(2000);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(!x.a.forward()); CHECK(x.sent.empty());
}

TEST(arbiter_engage_sequence_hold_arm_engage) {
    A x; x.run(600);
    CHECK(x.a.request(Req::ENGAGE, x.now).empty());
    CHECK(x.a.mode() == Mode::ENGAGING); CHECK(!x.a.forward());       // the gate opens only in AUTO
    x.run(1000);
    CHECK(x.a.mode() == Mode::AUTO); CHECK(x.a.forward());
    CHECK_EQ(x.sent.size(), size_t(3));
    CHECK(x.sent[0] == MavAct::SET_HOLD); CHECK(x.sent[1] == MavAct::ARM); CHECK(x.sent[2] == MavAct::ENGAGE);
}

TEST(arbiter_engage_refused_without_connector_link_or_position) {
    {   A x; x.health = false; x.run(600); CHECK(x.a.request(Req::ENGAGE, x.now) == "no connector"); }
    {   A x; x.link = Link::STALE; x.run(600); CHECK(x.a.request(Req::ENGAGE, x.now) == "link not UP"); }
    {   A x; x.ekf = false; x.run(600); CHECK(x.a.request(Req::ENGAGE, x.now) == "no EKF position"); }
    {   A x; x.run(600); x.a.request(Req::ESTOP, x.now); CHECK(!x.a.request(Req::ENGAGE, x.now).empty()); }
}

TEST(arbiter_arm_is_retried_then_given_up) {
    A x; x.obey = false; x.rmode = mav::HOLD; x.run(600);
    CHECK(x.a.request(Req::ENGAGE, x.now).empty());
    x.run(9000);
    CHECK(x.a.mode() == Mode::ENGAGING); CHECK(x.count(MavAct::ARM) >= 4 && x.count(MavAct::ARM) <= 6);
    x.run(25000);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason().find("not armed") != std::string::npos);
    CHECK_EQ(x.count(MavAct::ENGAGE), 0);
    CHECK(x.sent.back() == MavAct::DISENGAGE);
}

TEST(arbiter_connector_refusal_ends_the_engage) {
    A x; x.obey = false; x.armed = true; x.rmode = mav::HOLD; x.run(600);
    CHECK(x.a.request(Req::ENGAGE, x.now).empty()); x.run(100);
    CHECK(!x.sent.empty() && x.sent.back() == MavAct::ENGAGE);
    x.a.on_mav_reply(MavAct::ENGAGE, "EKF", x.now);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason() == "refused: EKF");
}

TEST(arbiter_link_stale_in_auto_is_an_estop) {
    A x; x.auto_mode();
    x.a.on_event(Ev::LINK_STALE, x.now);
    CHECK(x.a.mode() == Mode::ESTOP); CHECK(!x.a.forward());
    x.run(100); CHECK(x.sent.back() == MavAct::ESTOP);
    CHECK(x.a.request(Req::ENGAGE, x.now) == "ESTOP: release first");
    CHECK(x.a.request(Req::RELEASE, x.now).empty()); CHECK(x.a.mode() == Mode::MANUAL);
}

TEST(arbiter_link_stale_in_manual_changes_nothing) {
    A x; x.run(600); x.a.on_event(Ev::LINK_STALE, x.now); x.run(200);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.sent.empty());
}

TEST(arbiter_yield_is_an_override_and_sends_nothing) {
    for (Ev e : {Ev::YIELD_MODE, Ev::YIELD_STICKS, Ev::YIELD_DISARMED}) {
        A x; x.auto_mode(); size_t n = x.sent.size();
        x.drive = Drive::YIELDED; x.rmode = mav::MANUAL;
        x.a.on_event(e, x.now); x.run(3000);
        CHECK(x.a.mode() == Mode::OVERRIDE); CHECK(!x.a.forward());
        CHECK_EQ(x.sent.size(), n);                           // the operator owns the chair: no request at all
        CHECK(x.a.request(Req::DISENGAGE, x.now).empty()); x.run(100);
        CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.sent.back() == MavAct::RELEASE);
        CHECK_EQ(x.count(MavAct::DISENGAGE), 0);              // no HOLD forced on the operator's mode
    }
}

TEST(arbiter_command_lost_goes_manual) {
    A x; x.auto_mode();
    x.drive = Drive::IDLE; x.rmode = mav::HOLD; x.a.on_event(Ev::CMD_HOLD, x.now); x.run(200);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason() == "command lost");
}

TEST(arbiter_missed_event_is_caught_from_health) {
    {   A x; x.auto_mode(); x.drive = Drive::YIELDED; x.run(1500); CHECK(x.a.mode() == Mode::OVERRIDE); }
    {   A x; x.auto_mode(); x.drive = Drive::IDLE; x.run(1500); CHECK(x.a.mode() == Mode::ESTOP); }   // unexplained
    {   A x; x.auto_mode(); x.drive = Drive::ESTOP; x.run(1500); CHECK(x.a.mode() == Mode::ESTOP); }
    {   A x; x.auto_mode(); x.drive = Drive::ZEROING; x.run(1500); CHECK(x.a.mode() == Mode::AUTO); }
}

TEST(arbiter_connector_process_gone_is_an_estop) {
    A x; x.auto_mode();
    x.health = false; x.run(2500);
    CHECK(x.a.mode() == Mode::ESTOP); CHECK(x.a.reason() == "connector silent"); CHECK(!x.a.forward());
}

TEST(arbiter_estop_is_repeated_until_the_connector_shows_it) {
    A x; x.auto_mode(); x.obey = false;
    x.a.request(Req::ESTOP, x.now); x.run(3500);
    CHECK(x.count(MavAct::ESTOP) >= 3);
    x.obey = true; x.run(1500);
    int n = x.count(MavAct::ESTOP); x.run(4000);
    CHECK_EQ(x.count(MavAct::ESTOP), n); CHECK(x.a.mode() == Mode::ESTOP);
}

TEST(arbiter_estop_from_every_mode_and_release_only_from_estop) {
    A x; x.run(600);
    CHECK(x.a.request(Req::RELEASE, x.now) == "not in ESTOP");
    x.a.request(Req::ESTOP, x.now); CHECK(x.a.mode() == Mode::ESTOP);
    CHECK(x.a.request(Req::DISENGAGE, x.now) == "ESTOP: release first");
    CHECK(x.a.request(Req::DISARM, x.now) == "ESTOP: release first");
    x.run(200);
    A y; y.run(600); y.a.request(Req::ENGAGE, y.now); y.a.request(Req::ESTOP, y.now); y.run(2000);
    CHECK(y.a.mode() == Mode::ESTOP); CHECK_EQ(y.count(MavAct::ENGAGE), 0);
}

TEST(arbiter_disengage_and_disarm) {
    A x; x.auto_mode();
    CHECK(x.a.request(Req::DISENGAGE, x.now).empty()); x.run(200);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.sent.back() == MavAct::DISENGAGE); CHECK(x.armed);
    CHECK(x.a.request(Req::DISARM, x.now).empty()); x.run(200);
    CHECK(!x.armed); CHECK(x.sent.back() == MavAct::DISARM);
}

TEST(arbiter_restarted_connector_is_an_estop) {
    // the supervisor restarts the connector within 0.1 s: its health never stops, but it starts DOWN / IDLE
    for (Link l : {Link::DOWN, Link::SYNC, Link::STALE}) {
        A x; x.auto_mode(); x.link = l; x.drive = Drive::IDLE; x.run(600);   // health at 2 Hz
        CHECK(x.a.mode() == Mode::ESTOP); CHECK(!x.a.forward());
        x.link = Link::UP; x.run(2500);
        CHECK(x.count(MavAct::ESTOP) >= 1); CHECK(x.drive == Drive::ESTOP); CHECK(!x.armed);
    }
}

TEST(arbiter_never_takes_the_operators_mode) {
    {   A x; x.auto_mode(); x.drive = Drive::YIELDED; x.rmode = mav::MANUAL; x.a.on_event(Ev::YIELD_MODE, x.now); x.run(600);
        CHECK(x.a.mode() == Mode::OVERRIDE);
        CHECK(x.a.request(Req::ENGAGE, x.now) == "operator has the chair: hand back in HOLD");
        size_t n = x.sent.size(); x.run(2000); CHECK_EQ(x.sent.size(), n);
        x.rmode = mav::HOLD; x.run(100);
        CHECK(x.a.request(Req::ENGAGE, x.now).empty()); x.run(1500); CHECK(x.a.mode() == Mode::AUTO); }
    {   A x; x.armed = true; x.rmode = mav::MANUAL; x.run(600);       // the operator drives, armed, in MANUAL
        CHECK(x.a.request(Req::ENGAGE, x.now) == "armed outside HOLD: the operator's"); x.run(2000);
        CHECK(x.sent.empty()); CHECK_EQ(x.rmode, uint32_t(mav::MANUAL)); }
    {   A x; x.rmode = mav::MANUAL; x.run(600);                      // disarmed in MANUAL (boot): HOLD is ours to set
        CHECK(x.a.request(Req::ENGAGE, x.now).empty()); x.run(1500); CHECK(x.a.mode() == Mode::AUTO); }
}

TEST(arbiter_connector_estop_event_latches) {
    A x; x.auto_mode(); x.a.on_event(Ev::ESTOP, x.now);
    CHECK(x.a.mode() == Mode::ESTOP); CHECK(!x.a.forward());
}

// ---- the controller's parking brake, and the stops it explains -------------------------------------------------------------
TEST(arbiter_a_lost_condition_is_an_explained_stop) {
    // CONDITION_LOST (the EKF or a failsafe): the connector asks for HOLD and says so. Nobody has to release an e-stop.
    A x; x.auto_mode();
    x.drive = Drive::IDLE; x.rmode = mav::HOLD; x.a.on_event(Ev::CONDITION_LOST, x.now); x.run(1500);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(!x.a.forward()); CHECK_EQ(x.count(MavAct::ESTOP), 0);
    CHECK(x.a.reason() == "position lost or failsafe");
}

TEST(arbiter_the_parking_brake_is_not_an_estop) {
    // it stood; the controller closed its brake and went to HOLD: RELEASE_NEEDED
    A x; x.auto_mode();
    x.drive = Drive::IDLE; x.rmode = mav::HOLD; x.a.on_event(Ev::RELEASE_NEEDED, x.now); x.run(1500);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(!x.a.forward()); CHECK_EQ(x.count(MavAct::ESTOP), 0); CHECK(x.armed);
    CHECK(x.a.reason() == "parking brake: release it, then engage");
}

TEST(arbiter_knows_the_brake_when_its_event_got_lost) {
    {   A x; x.auto_mode(); x.brake = mav::Brake::SET; x.drive = Drive::IDLE; x.rmode = mav::HOLD; x.run(1500);       // the state still says it
        CHECK(x.a.mode() == Mode::MANUAL); CHECK_EQ(x.count(MavAct::ESTOP), 0); }
    for (Drive d : {Drive::IDLE, Drive::YIELDED}) {                     // ... or both are lost, and it had stood for 5 s
        A x; x.auto_mode(); x.a.on_command(0, 0, x.now); x.run(uint64_t(1000 * chair::num::stand_to_brake));
        x.drive = d; x.rmode = mav::HOLD; x.run(1500);
        CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason().find("parking brake") == 0); CHECK_EQ(x.count(MavAct::ESTOP), 0);
    }
    {   A x; x.auto_mode(); x.a.on_command(0, 0, x.now); x.run(5000); x.a.on_command(0.3f, 0, x.now);                // it drove again: unexplained
        x.drive = Drive::IDLE; x.rmode = mav::HOLD; x.run(1500); CHECK(x.a.mode() == Mode::ESTOP); }
}

TEST(arbiter_waits_for_people_as_long_as_the_controller) {
    // told to stand, it stays in AUTO for as long as the brake is open; whenever that closes after 5 s, it is the brake
    for (double s : {6.0, 12.0, chair::num::stand_to_brake_people}) {
        A x; x.auto_mode(); const uint64_t n = uint64_t(1000 * s) / 100;
        for (uint64_t i = 0; i < n; ++i) { x.a.on_command(0, 0, x.now); x.run(100); CHECK(x.a.mode() == Mode::AUTO); CHECK(x.a.forward()); }
        x.drive = Drive::IDLE; x.rmode = mav::HOLD; x.run(1500);
        CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason().find("parking brake") == 0); CHECK_EQ(x.count(MavAct::ESTOP), 0);
    }
}

TEST(arbiter_the_brakes_hold_is_not_the_operators_hand) {
    {   A x; x.auto_mode(); x.rmode = mav::HOLD; x.drive = Drive::YIELDED; x.a.on_event(Ev::YIELD_MODE, x.now); x.run(200);      // the mode came first
        CHECK(x.a.mode() == Mode::OVERRIDE); x.brake = mav::Brake::SET; x.a.on_event(Ev::RELEASE_NEEDED, x.now); x.run(200);
        CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason().find("parking brake") == 0); }
    {   A x; x.auto_mode(); x.rmode = mav::MANUAL; x.drive = Drive::YIELDED; x.a.on_event(Ev::YIELD_MODE, x.now); x.run(200);    // a person's, and the brake later
        x.brake = mav::Brake::SET; x.a.on_event(Ev::RELEASE_NEEDED, x.now); x.run(200); CHECK(x.a.mode() == Mode::OVERRIDE); }
}

TEST(arbiter_only_a_person_ends_the_brake) {
    A x; x.auto_mode(); x.brake = mav::Brake::SET; x.drive = Drive::YIELDED; x.rmode = mav::HOLD; x.a.on_event(Ev::RELEASE_NEEDED, x.now);
    x.run(600); const size_t n = x.sent.size(); x.run(8000);
    CHECK_EQ(x.sent.size(), n);                                           // nothing is asked of the controller, whatever the time
    x.brake = mav::Brake::RELEASED; x.run(3000);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(!x.a.forward()); CHECK_EQ(x.sent.size(), n);              // released is not engaged
    CHECK(x.a.request(Req::ENGAGE, x.now).empty()); x.run(1500);
    CHECK(x.a.mode() == Mode::AUTO); CHECK(x.sent[n] == MavAct::RELEASE);                                // the connector's yield first
}

TEST(arbiter_a_persons_word_ends_the_yield_after_the_brake) {
    // the controller closed its brake by itself. Its report and its HOLD come in either order, and the connector has yielded.
    for (Req word : {Req::DISENGAGE, Req::DISARM}) for (int order : {0, 1, 2}) {
        A x; x.auto_mode(); x.drive = Drive::YIELDED;
        const auto hold = [&] { x.rmode = mav::HOLD; x.a.on_event(Ev::YIELD_MODE, x.now); };
        const auto brake = [&] { x.brake = mav::Brake::SET; x.a.on_event(Ev::RELEASE_NEEDED, x.now); };
        if (order == 0) { brake(); x.run(40); hold(); }
        else if (order == 1) { hold(); x.run(40); brake(); }
        else hold();                                                                   // the brake's report got lost
        x.run(3000);
        CHECK(x.drive == Drive::YIELDED); CHECK_EQ(x.count(MavAct::RELEASE), 0);       // nothing by itself, whatever the time
        CHECK(x.a.request(word, x.now).empty()); x.run(200);
        CHECK(x.drive == Drive::IDLE); CHECK_EQ(x.count(MavAct::RELEASE), 1);          // now it can be armed again
        CHECK(x.a.mode() == Mode::MANUAL); CHECK(!x.a.forward()); CHECK_EQ(x.count(MavAct::ESTOP), 0);
        if (word == Req::DISARM) CHECK(x.sent.back() == MavAct::DISARM);
    }
}

TEST(arbiter_a_yield_stays_while_somebody_has_the_chair) {
    for (Req word : {Req::DISENGAGE, Req::DISARM}) for (uint32_t m : {uint32_t(mav::MANUAL), uint32_t(mav::GUIDED)}) {
        // the brake came first, so there is no OVERRIDE; then the rider took the chair
        A x; x.auto_mode(); x.brake = mav::Brake::SET; x.a.on_event(Ev::RELEASE_NEEDED, x.now); x.drive = Drive::YIELDED; x.rmode = m; x.run(600);
        CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.drive == Drive::YIELDED);
        CHECK(x.a.request(word, x.now).empty()); x.run(200);
        CHECK_EQ(x.count(MavAct::RELEASE), 0); CHECK(x.drive == Drive::YIELDED); CHECK_EQ(x.rmode, m);
    }
    A y; y.auto_mode(); y.drive = Drive::YIELDED; y.rmode = mav::MANUAL; y.a.on_event(Ev::YIELD_MODE, y.now); y.run(600);
    CHECK(y.a.request(Req::DISARM, y.now).empty()); y.run(200); CHECK_EQ(y.count(MavAct::RELEASE), 0);
}

TEST(arbiter_an_estop_is_never_released_by_a_disengage_or_a_disarm) {
    for (Req word : {Req::DISENGAGE, Req::DISARM}) {
        A x; x.auto_mode(); x.drive = Drive::YIELDED; x.rmode = mav::HOLD; x.run(100); x.a.request(Req::ESTOP, x.now); x.run(600);
        CHECK(x.a.request(word, x.now) == "ESTOP: release first"); x.run(200);
        CHECK_EQ(x.count(MavAct::RELEASE), 0); CHECK(x.drive == Drive::ESTOP);
        // the connector stands in an e-stop that this arbiter does not know of (it was started anew)
        A y; y.drive = Drive::ESTOP; y.rmode = mav::HOLD; y.run(600);
        CHECK(y.a.request(word, y.now).empty()); y.run(200); CHECK_EQ(y.count(MavAct::RELEASE), 0);
    }
}

TEST(arbiter_an_engage_against_the_brake_says_so) {
    A x; x.armed = true; x.rmode = mav::HOLD; x.brake = mav::Brake::SET; x.obey = false; x.run(600);
    CHECK(x.a.request(Req::ENGAGE, x.now).empty()); x.run(100); CHECK(x.sent.back() == MavAct::ENGAGE);
    x.a.on_event(Ev::ENGAGE_FAILED, x.now); x.a.on_event(Ev::RELEASE_NEEDED, x.now); x.run(200);
    CHECK(x.a.mode() == Mode::MANUAL); CHECK(x.a.reason() == "parking brake: release it, then engage"); CHECK_EQ(x.count(MavAct::ESTOP), 0);
}

TEST(arbiter_an_estop_stays_one_whatever_the_brake_does) {
    A x; x.auto_mode(); x.brake = mav::Brake::SET; x.a.request(Req::ESTOP, x.now); x.a.on_event(Ev::RELEASE_NEEDED, x.now); x.run(500);
    CHECK(x.a.mode() == Mode::ESTOP);
    A y; y.auto_mode(); y.a.on_event(Ev::RELEASE_NEEDED, y.now); y.a.on_event(Ev::LINK_STALE, y.now); CHECK(y.a.mode() == Mode::MANUAL);
}

CHECK_MAIN()
