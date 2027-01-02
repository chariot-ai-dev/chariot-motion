// The follower on a simple chair: a command takes effect after a delay, and speed and turn follow it with a lag.
#include "guard/follower.hh"

#include <algorithm>
#include <cmath>
#include <deque>
#include <limits>

#include "test/check.hh"

using namespace chair;
namespace num = chair::num;

namespace {
constexpr uint64_t kT0 = 20'000'000'000ull;
uint64_t at_s(double t) { return kT0 + uint64_t(t * 1e9); }

struct Chair {
    Pose2 p; double v = 0, w = 0, delay = num::brake_delay, lag = 0.12; std::deque<std::pair<double, double>> way;
    void go(double cv, double cw, double dt) {                           // 20 ms under this command
        way.push_back({cv, cw});
        const size_t late = size_t(std::lround(delay / dt));
        const auto now = way.size() > late ? way[way.size() - 1 - late] : std::pair{0.0, 0.0};
        for (int i = 0; i < 20; ++i) {
            const double h = dt / 20;
            v += (now.first - v) * std::min(1.0, h / std::max(lag, 1e-3)); w += (now.second - w) * std::min(1.0, h / std::max(lag, 1e-3));
            p.x += v * h * std::cos(p.heading); p.y += v * h * std::sin(p.heading); p.heading = wrap(p.heading + w * h);
        }
        if (way.size() > 40) way.pop_front();
    }
    PoseAt pose(double t) const { PoseAt o; o.t_ns = at_s(t); o.epoch = 3; o.p = p; o.v = float(v); o.w = float(w); return o; }
};

// A whole journey as a function of time: curve K(s), to S_END, backwards or not, with a comfortable start and stop.
struct Journey {
    double end, v, k1 = 0, k2 = 0; bool back = false;
    std::vector<PlanPoint> all;
    Journey(double end_, double v_, double a = 0, double b = 0, bool back_ = false) : end(end_), v(v_), k1(a), k2(b), back(back_) {
        double s = 0, t = 0, sp = 0, x = 0, y = 0, h = 0; const double dt = 0.001; int i = 0;
        for (;; ++i) {
            const double k = s < end / 2 ? k1 : k2, d = back ? -1 : 1;
            if (i % 50 == 0) all.push_back({float(t), float(x), float(y), float(h), float(d * sp), float(d * sp * k)});
            if (s >= end - 1e-4 || t > 60) break;
            sp = std::min({v, sp + 0.9 * num::accel_max * dt, std::sqrt(2 * 0.9 * num::decel_comfort * std::max(end - s, 1e-7))});
            s += sp * dt; x += d * sp * dt * std::cos(h); y += d * sp * dt * std::sin(h); h += d * sp * dt * k; t += dt;
        }
        all.push_back({float(t + 0.05), float(x), float(y), float(h), 0, 0});
    }
    // The plan made at t: 48 points from there (2.4 s), and a way that stops.
    Plan plan(double t, uint32_t seq) const {
        Plan p; p.seq = seq; p.t_ns = at_s(t); p.epoch = 3; p.result = PlanResult::good;
        size_t i = std::min(size_t(t / 0.05), all.size() - 2);
        for (; i < all.size() && p.n_way < 48; ++i) { p.way[p.n_way] = all[i]; p.way[p.n_way++].t = float(all[i].t - t); }
        const PlanPoint a = p.way[0]; double x = a.x, y = a.y, h = a.heading, sp = a.v; const double k = a.v != 0 ? a.w / a.v : 0;
        for (int j = 0; j < 24; ++j) {
            p.stop[p.n_stop++] = {float(j * 0.1), float(x), float(y), float(h), float(sp), float(sp * k)};
            const double n = std::copysign(std::max(0.0, std::fabs(sp) - num::decel_comfort * 0.1), sp), by = (sp + n) / 2 * 0.1;
            x += by * std::cos(h + by * k / 2); y += by * std::sin(h + by * k / 2); h += by * k; sp = n;
        }
        return p;
    }
    PlanPoint at(double t) const { return all[std::min(size_t(std::max(t, 0.0) / 0.05 + 0.5), all.size() - 1)]; }
};

struct Ride { double beside = 0, behind = 0, over = -1e9, end_off = 0, v_end = 0, turn = 0, v_most = 0, jump = 0, jump_w = 0; };
Ride ride(const Journey& j, double lag, double delay, double replan, Pose2 start = {}) {
    Chair c; c.lag = lag; c.delay = delay; c.p = start; guard::Follower f; Ride r;
    Plan p; uint32_t seq = 0; double next = 0, pv = 0, pw = 0; const PlanPoint e = j.all.back();
    const double T = j.all.back().t + 2;
    for (double t = 0; t < T; t += 0.02) {
        if (t >= next - 1e-9) { p = j.plan(t, ++seq); next += replan; }
        float v, w; f.step(at_s(t), c.pose(t), p, v, w);
        r.jump = std::max(r.jump, std::fabs(v - pv) / 0.02); r.jump_w = std::max(r.jump_w, std::fabs(w - pw) / 0.02); pv = v; pw = w;
        r.v_most = std::max<double>(r.v_most, std::fabs(v)); r.turn = std::max<double>(r.turn, std::fabs(w));
        const PlanPoint q = j.at(t); const double dx = c.p.x - q.x, dy = c.p.y - q.y, h = q.heading;
        if (t > 2 || (start.x == 0 && start.y == 0)) { r.beside = std::max(r.beside, std::fabs(-std::sin(h) * dx + std::cos(h) * dy)); r.behind = std::max(r.behind, std::fabs(std::cos(h) * dx + std::sin(h) * dy)); }
        r.over = std::max(r.over, (j.back ? -1 : 1) * (std::cos(e.heading) * (c.p.x - e.x) + std::sin(e.heading) * (c.p.y - e.y)));
        c.go(v, w, 0.02);
    }
    r.end_off = std::hypot(c.p.x - e.x, c.p.y - e.y); r.v_end = c.v;
    return r;
}
void fine(const char* name, const Ride& r, double beside, double behind) {
    std::printf("  %-34s beside %.3f  behind %.3f  over its end %+.3f  stands %.3f m off\n", name, r.beside, r.behind, r.over, r.end_off);
    CHECK(r.beside <= beside); CHECK(r.behind <= behind); CHECK(r.over <= 0.005); CHECK(r.end_off <= 0.05); CHECK(std::fabs(r.v_end) < 0.005);
    CHECK(r.jump <= num::decel_sure + 1e-3); CHECK(r.jump_w <= num::turn_accel_max + 1e-3); CHECK(r.v_most <= num::speed_max + 1e-6); CHECK(r.turn <= num::turn_max + 1e-6);
}
}  // namespace

TEST(it_keeps_to_the_way_and_stands_at_its_end) {
    fine("straight, 1.5 m/s", ride({8, 1.5}, 0.12, 0.1, 0.1), 0.01, 0.20);
    fine("straight, slow chair", ride({8, 1.2}, 0.25, 0.1, 0.1), 0.01, 0.30);
    fine("a curve of 2 m, 0.8 m/s", ride({6, 0.8, 0.5, 0.5}, 0.12, 0.1, 0.1), 0.05, 0.15);
    fine("an S of 1.25 m, 0.5 m/s", ride({5, 0.5, 0.8, -0.8}, 0.12, 0.1, 0.1), 0.08, 0.15);      // the turn cannot change at once
    fine("backwards", ride({3, 0.5, 0, 0, true}, 0.12, 0.1, 0.1), 0.01, 0.12);
    fine("backwards in an S", ride({4, 0.4, 0.8, -0.8, true}, 0.12, 0.1, 0.1), 0.06, 0.12);
    fine("no delay and no lag", ride({5, 1.0, 0.3, -0.3}, 0.0, 0.0, 0.1), 0.06, 0.15);
}

TEST(it_comes_back_to_the_way) {
    for (bool back : {false, true}) {
        const Ride r = ride({8, 0.8, 0, 0, back}, 0.12, 0.1, 0.1, {back ? 0.1 : -0.1, 0.25, 0.15});
        std::printf("  from 0.25 m beside%s: stands %.3f m off, over %+.3f\n", back ? ", backwards" : "", r.end_off, r.over);
        CHECK(r.end_off < 0.06); CHECK(r.over <= 0.005); CHECK(r.turn <= num::turn_max + 1e-6);
    }
}

TEST(without_a_good_plan_it_takes_the_way_to_stop) {
    const Journey j(20, 1.0, 0.2, 0.2);
    for (int why = 0; why < 6; ++why) {
        Chair c; guard::Follower f; Plan p; float v = 0, w = 0; bool on = true; double stood = -1, x = 0; const double lost = 4.0;
        for (double t = 0; t < 9; t += 0.02) {
            const bool gone = t >= lost - 1e-9;
            if (!gone) { if (std::fmod(t + 1e-9, 0.1) < 0.02) p = j.plan(t, uint32_t(t * 10) + 1); }
            if (gone && why == 1) p.result = PlanResult::stop;
            if (gone && why == 2) f.refuse(p.seq);
            if (gone && why == 3) p.epoch = 4;
            if (gone && why == 4) p = Plan{};
            if (gone && why == 5) p.way[7].x = std::numeric_limits<float>::quiet_NaN();
            on = f.step(at_s(t), c.pose(t), p, v, w);
            CHECK(std::isfinite(v) && std::isfinite(w));
            if (!gone) { CHECK(on); x = c.p.x; }
            const double since = why == 0 ? lost - 0.1 + num::plan_age_max : lost;       // why 0: no newer one comes
            if (t > since + 0.03) CHECK(!on);
            if (stood < 0 && gone && std::fabs(c.v) < 0.01) stood = t - lost;
            c.go(v, w, 0.02);
        }
        CHECK(!on); CHECK_NEAR(v, 0, 1e-6); CHECK(stood > 0 && stood < 3.0); CHECK(f.reason() == Reason::fault);
        std::printf("  why %d: stands after %.2f s, %.2f m on\n", why, stood, std::hypot(c.p.x - x, c.p.y));
    }
}

TEST(a_newer_plan_takes_over_from_a_refused_one) {
    const Journey j(10, 0.8); Chair c; guard::Follower f; float v, w;
    Plan p = j.plan(0, 5); f.refuse(5); CHECK(!f.step(at_s(0), c.pose(0), p, v, w));
    p = j.plan(0, 6); CHECK(f.step(at_s(0.02), c.pose(0.02), p, v, w)); CHECK(f.reason() == Reason::none);
}

namespace {
// The chair drives a journey; at V0, while it gets faster, goes steadily or slows down already, the planner says stop, with a way to stop from there: as it
// went on for brake_delay, then decel_sure, in the bend it is in.
enum class Was { faster, steady, slower };
struct Halt { double top = 0, after = 0, way = 0, needs = 0, peak = 0, rise = 0, bend = 0, jump = 0; };
Halt halt(Was was, double v0, double k, bool back, double lag, double wrong = 0) {
    const Journey j(was == Was::slower ? 4 : 12, was == Was::steady ? v0 : num::speed_max, k, k, back);
    Chair c; c.lag = lag; guard::Follower f; Plan p; uint32_t seq = 0; float v = 0, w = 0; Halt r; bool over = false, fast = false;
    double t = 0, next = 0, at0 = 0, h0 = 0, had = 0, before = 0, rate = 0; const double d = back ? -1 : 1;
    std::deque<double> speeds;
    for (; t < 30; t += 0.02) {
        fast |= d * c.v > v0 + 0.1;
        const bool now = was == Was::faster ? d * c.v >= v0 : was == Was::steady ? t > 4 : fast && d * c.v <= v0;
        if (!over && now) {
            over = true; at0 = t; h0 = c.p.heading; had = d * c.v; before = d * v; r.top = had;
            p = {}; p.seq = ++seq; p.t_ns = at_s(t); p.epoch = 3; p.result = PlanResult::stop;
            double x = c.p.x, y = c.p.y, h = h0, sp = had;
            for (int i = 0; i < 24; ++i) {
                p.stop[p.n_stop++] = {float(i * 0.1), float(x), float(y), float(h), float(d * sp), float(d * sp * k)};
                const double n = i ? std::max(0.0, sp - num::decel_sure * 0.1) : sp, by = d * (sp + n) / 2 * 0.1;
                x += by * std::cos(h + by * k / 2); y += by * std::sin(h + by * k / 2); h += by * k; sp = n;
            }
            r.needs = had * num::brake_delay + had * had / (2 * num::decel_sure);
        }
        if (!over && t >= next - 1e-9) { p = j.plan(t, ++seq); next += 0.1; }
        PoseAt q = c.pose(t); if (over && wrong != 0) q.v = float(d * wrong);
        f.step(at_s(t), q, p, v, w);
        if (over) { CHECK(d * v >= 0); r.jump = std::max(r.jump, before - d * v); before = d * v; }
        const double old = c.v; c.go(v, w, 0.02);
        if (!over) { rate = d * (c.v - old) / 0.02; continue; }
        const double a = d * (c.v - old) / 0.02; r.peak = std::max(r.peak, -a); r.rise = std::max(r.rise, (rate - a) / 0.02); rate = a;
        r.top = std::max(r.top, d * c.v); r.way += std::fabs(c.v) * 0.02;
        if (r.after == 0 && d * c.v < had - 0.1) r.after = t + 0.02 - at0;
        if (std::fabs(c.v) < 0.003) break;
    }
    CHECK(over && std::fabs(c.v) < 0.01);
    r.top -= had; r.bend = std::fabs(wrap(c.p.heading - h0)) - std::fabs(k) * r.way;
    return r;
}
}  // namespace

// It gets faster until the stop has come through to the wheels, and no longer. The follower that lowered its last command step by step went on for 0.2 s.
TEST(a_stop_slows_it_down_at_once) {
    const char* name[] = {"faster", "steady", "slower"};
    for (double lag : {0.12, 0.15}) for (bool back : {false, true}) for (Was was : {Was::faster, Was::steady, Was::slower}) for (double v0 : {0.5, 1.3}) for (double k : {0.0, 0.4}) {
        if (back && v0 > 1) continue;
        const Halt r = halt(was, v0, k, back, lag);
        std::printf("  %s%s at %.1f m/s, bend %.1f, lag %.2f: +%.3f m/s, 0.1 m/s less after %.2f s, stands after %.3f m (counted with %.3f), %.2f m/s2, rise %.0f m/s3, command down by %.2f, heading %+.3f\n",
                    back ? "back, " : "", name[int(was)], v0, k, lag, r.top, r.after, r.way, r.needs, r.peak, r.rise, r.jump, r.bend);
        CHECK(r.top <= num::accel_max * (num::brake_delay + 0.03)); CHECK(r.after <= 0.36); CHECK(r.peak <= 1.3); CHECK(r.way <= r.needs + (lag > guard::FollowSettings{}.lag ? 0.08 : 0.05)); CHECK(std::fabs(r.bend) < 0.05);
    }
}

// What is measured is wrong: then at most one step more than it lowers the command anyhow, and it still comes to stand.
TEST(a_stop_does_not_believe_a_speed_far_from_the_command) {
    for (double wrong : {-2.0, -0.01, 0.01, 4.0, std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()}) for (Was was : {Was::faster, Was::steady})
        CHECK(halt(was, 1.3, 0.3, false, 0.12, wrong).jump <= 2 * num::decel_sure * 0.02 + 1e-5);
}

TEST(a_bad_pose_or_time_stops) {
    const Journey j(10, 0.8);
    const auto stops = [&](auto&& change) {
        guard::Follower f; f.sent(0.5f, 0.2f); Chair c; PoseAt p = c.pose(1); Plan q = j.plan(1, 1); change(p, q); float v = 9, w = 9;
        CHECK(!f.step(at_s(1), p, q, v, w)); CHECK(v < 0.5f && v >= 0 && w < 0.2f); for (int i = 0; i < 60; ++i) f.step(at_s(1.02 + 0.02 * i), p, q, v, w); CHECK_EQ(v, 0.0f); CHECK_EQ(w, 0.0f);
    };
    stops([](PoseAt& p, Plan&) { p.t_ns = 0; });
    stops([](PoseAt& p, Plan&) { p.t_ns -= 300'000'000; });
    stops([](PoseAt& p, Plan&) { p.p.x = std::numeric_limits<double>::quiet_NaN(); });
    stops([](PoseAt&, Plan& q) { q.t_ns = 0; });
    stops([](PoseAt&, Plan& q) { q.t_ns += 10'000'000'000ull; });
    stops([](PoseAt&, Plan& q) { q.n_way = 1; q.n_stop = 0; });
    stops([](PoseAt&, Plan& q) { q.way[3].t = q.way[2].t; q.n_stop = 99; });
}

CHECK_MAIN()

// What the faults or the last check cut is told to it by sent(). Every plan begins at the speed the chair has and gets faster; the chair never does. It has to stay
// on the plans' bend: with the turn of the faster chair each plan would begin from more bend than the one before.
TEST(cut_to_less_than_the_plan_it_keeps_its_bend) {
    for (const double bend : {0.7, -0.7}) for (const double cap : {0.5, 0.2}) {
        const Journey j(12, 1.4, bend, bend);
        double begins = 0; while (j.at(begins).v < cap) begins += 0.05;
        Chair c; c.v = cap; c.w = cap * bend; c.way.assign(20, {c.v, c.w});
        guard::Follower f; f.sent(float(c.v), float(c.w));
        Plan p; double most = 0, least = 9;
        for (int k = 0; k < 150; ++k) {
            const double t = k * 0.02;
            if (k % 5 == 0) {                                            // the whole journey is one circle: laid so that it begins where the chair is
                p = j.plan(begins, uint32_t(k + 1)); p.t_ns = at_s(t);
                const PlanPoint a = p.way[0]; const Pose2 back = inverse(Pose2{a.x, a.y, a.heading});
                for (uint32_t i = 0; i < p.n_way; ++i) { PlanPoint& q = p.way[i]; const Pose2 o = compose(c.p, compose(back, Pose2{q.x, q.y, q.heading})); q.x = float(o.x); q.y = float(o.y); q.heading = float(o.heading); }
            }
            float v, w; f.step(at_s(t), c.pose(t), p, v, w);
            if (v > cap) { w *= float(cap / v); v = float(cap); }
            f.sent(v, w); c.go(v, w, 0.02);
            if (k > 75) { most = std::max(most, c.w / c.v / bend); least = std::min(least, c.w / c.v / bend); }
        }
        std::printf("  bend %+.1f, cut to %.1f m/s: driven %.2f to %.2f of it\n", bend, cap, least, most);
        // the rest: the plan's place is compared by time, and a faster chair would be farther round by now
        CHECK(most < (cap > 0.4 ? 1.12 : 1.25)); CHECK(least > 0.95);
    }
}
