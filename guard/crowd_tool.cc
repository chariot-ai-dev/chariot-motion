// crowd_tool: what the last check costs in a crowd. Not a test: numbers for a decision.
//   crowd_tool [runs]
// A hall of 24 x 8 m, people who walk straight on and give way to nobody, and a chair that wants to drive straight through
// at 0.8 m/s and does not steer: the worst crowd and the dullest planner. So it says how much way the check takes away
// from a planner that leaves it everything, for several settings of it, and how often the hull met somebody.
#include <cstdio>
#include <cstdlib>
#include <vector>

#include "guard/chair_guard.hh"
#include "guard/world_for_tests.hh"

using namespace drawn;

namespace {
double uni(std::mt19937& r, double a, double b) { return std::uniform_real_distribution<double>(a, b)(r); }
struct Sum { double way = 0, time = 0, slower = 0, stood = 0, met = 0, met_fast = 0; };

// how: the settings; off: everything passes
Sum run(double density, double stand, guard::CheckSettings how, bool off, double sigma, double sigma_v, int runs, unsigned seed) {
    Sum sum; static Map m; constexpr double kX = 24, kY = 8, kDt = 0.02;
    m.draw(Scene{}, {}, 1, 1);
    for (int n = 0; n < runs; ++n) {
        std::mt19937 r(seed + unsigned(n)); std::normal_distribution<double> g(0, 1);
        struct Walker { double x, y, vx, vy, ex, ey; bool on; };
        std::vector<Walker> all;
        for (int i = 0; i < int(density * kX * kY + 0.5); ++i) {
            const double a = uni(r, -kPi, kPi), v = uni(r, 0, 1) < stand ? 0 : uni(r, 0.6, 1.4);
            Walker w{uni(r, -kX / 2, kX / 2), uni(r, -kY / 2, kY / 2), v * std::cos(a), v * std::sin(a), 0, 0, false};
            if (v == 0 && std::fabs(w.y) < 0.8) w.y += w.y < 0 ? -0.8 : 0.8;     // who stands does not stand in its lane for ever
            all.push_back(w);
        }
        guard::ChairGuard chair{how, {}, {}}; guard::Seen in; double x = 0, v = 0, fx = 0; std::vector<double> late(6, 0.0);
        for (int k = 0; k < int(40 / kDt); ++k) {
            const uint64_t now = 1'000'000'000ull + uint64_t(k) * 20'000'000ull;
            in.pose.t_ns = now; in.pose.epoch = 1; in.pose.p = {x, 0, 0}; in.pose.v = float(v);
            in.map = m.view; in.map.t_ns = now - 60'000'000; in.map.pose = in.pose.p;
            in.views.n = 1; in.views.v[0] = {0, 0, float(kPi), now - 60'000'000, true};
            in.tracks.t_ns = now; in.tracks.epoch = 1; in.tracks.n = 0;
            bool met = false;
            for (auto& w : all) {
                w.x += w.vx * kDt; w.y += w.vy * kDt;
                if (w.x - x > kX / 2) w.x -= kX; else if (w.x - x < -kX / 2) w.x += kX;
                if (std::fabs(w.y) > kY / 2) w.vy = -std::copysign(w.vy, w.y);
                if (k % 5 == 0) { w.ex = sigma * g(r); w.ey = sigma * g(r); }
                const double d = to_disc({x, 0, 0}, kHullB, w.x, w.y) - 0.25;
                if (d < 0 && !w.on) { met |= v > 0.05 && w.x > x + num::hull_front; w.on = true; } else if (d > 0.1) w.on = false;
                if (std::hypot(w.x - x, w.y) > 4 || in.tracks.n == in.tracks.t.size()) continue;
                Track t; t.kind = TrackKind::person; t.x = float(w.x + w.ex); t.y = float(w.y + w.ey); t.vx = float(w.vx); t.vy = float(w.vy);
                t.p_xx = t.p_yy = float(sigma * sigma); t.sigma_v = float(sigma_v); in.tracks.t[in.tracks.n++] = t;
            }
            if (k % 5 == 0) {
                Plan& p = in.plan; p = Plan{}; p.seq = uint32_t(k); p.t_ns = now; p.epoch = 1; p.result = PlanResult::good;
                double sx = x, sv = v;
                for (int i = 0; i < 30; ++i) { p.way[p.n_way++] = {0.1f * float(i), float(sx), 0, 0, float(sv), 0}; const double nv = std::min(0.8, sv + 0.06); sx += (sv + nv) / 2 * 0.1; sv = nv; }
                p.n_stop = 2; p.stop[0] = {0, float(x), 0, 0, 0, 0}; p.stop[1] = {1, float(x), 0, 0, 0, 0};
            }
            if (off) in.tracks.n = 0;
            const guard::Out o = chair.step(now, in, false);
            late.push_back(double(o.v)); fx = late[late.size() - 6];
            v += std::clamp(fx - v, -num::decel_sure * kDt, num::decel_sure * kDt); x += v * kDt;
            sum.time += kDt; sum.slower += o.share > 0 && o.share < 1 ? kDt : 0; sum.stood += v < 0.02 ? kDt : 0; sum.met += met; sum.met_fast += met && v > 0.3;
        }
        sum.way += x;
    }
    return sum;
}
}  // namespace

int main(int argc, char** argv) {
    const int runs = argc > 1 ? std::atoi(argv[1]) : 20;
    guard::CheckSettings now, place = now, one = now, both = now, wide = now;
    place.sure_speed = 0; one.sure_place = 1; both.sure_place = 0; both.sure_speed = 0; wide.sure_place = 3; wide.sure_speed = 2;
    std::printf("people/m2  setting                        way in 40 s   stood   slower   met ahead, moving (over 0.3 m/s)   per 100 m\n");
    for (const double d : {0.1, 0.3, 0.5})
        for (const auto& [name, s, off] : {std::tuple{"no check", now, true}, {"as it is (2 sigma, 1 sigma t)", now, false}, {"place only (2, 0)", place, false}, {"(1, 1)", one, false}, {"no covariance (0, 0)", both, false}, {"wide (3, 2)", wide, false}}) {
            const Sum r = run(d, 0.2, s, off, 0.07, 0.2, runs, 5);
            std::printf("%.1f        %-30s %6.1f m      %4.1f %%  %4.1f %%   %5.0f (%.0f)   %.2f\n", d, name, r.way / runs, 100 * r.stood / r.time, 100 * r.slower / r.time, r.met, r.met_fast, 100 * r.met / std::max(r.way, 1.0));
        }
}
