// look_bench: what one look of the last check, and one whole step of the guard, costs in a full scene. Not a test.
//   look_bench [looks]
// The scene: 24 people followed, 150 cells of people nobody follows, two walls and a road, the chair in a bend. Once with the way
// free, so that every way is looked at to its end, and once with somebody ahead, so that the softer commands are tried.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <random>
#include <vector>

#include "guard/chair_guard.hh"
#include "guard/world_for_tests.hh"

using namespace drawn;

namespace {
Track person(double x, double y, double vx, double vy, double sigma) {
    Track t; t.kind = TrackKind::person; t.x = float(x); t.y = float(y); t.vx = float(vx); t.vy = float(vy); t.p_xx = t.p_yy = float(sigma * sigma); t.looks = 9; return t;
}
double us() { timespec t; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return double(t.tv_sec) * 1e6 + double(t.tv_nsec) * 1e-3; }
void say(const char* what, std::vector<double>& t, int passed) {
    std::sort(t.begin(), t.end()); double sum = 0; for (double x : t) sum += x;
    std::printf("%-34s mean %7.1f  median %7.1f  99 %% %7.1f  worst %7.1f us   passed %.0f %%\n", what, sum / double(t.size()), t[t.size() / 2], t[t.size() * 99 / 100], t.back(), 100.0 * passed / double(t.size()));
}
}  // namespace

int main(int argc, char** argv) {
    const int n = argc > 1 ? std::max(100, std::atoi(argv[1])) : 2000;
    for (const bool ahead : {false, true}) for (const double v : {0.8, 1.5}) {
        std::mt19937 r(7); const auto uni = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(r); };
        static Map m; Scene s; s.v = v; s.w = 0.3; const uint64_t now = 10'000'000'000ull;
        s.things = {quad(3, 3.2, 0, 5, 0.1, Cls::wall), quad(3, -3.2, 0, 5, 0.1, Cls::wall), quad(7, 0, 0, 1, 6, Cls::floor, Use::road)};
        m.draw(s, s.chair, now - 60'000'000, 1);
        for (int k = 0; k < 150;) {                                      // beside the way, in groups, as legs and bodies leave them
            const double x = uni(-3, 5), y = (uni(0, 1) < 0.5 ? -1 : 1) * uni(1.6, 2.8);
            for (int j = 0; j < 6 && k < 150; ++j) { const int ix = int((x + 8) * 10) + j % 3, iy = int((y + 8) * 10) + j / 3; uint8_t& c = m.cls[size_t(iy) * kN + size_t(ix)]; if (c != uint8_t(Cls::person)) c = uint8_t(Cls::person); ++k; }
        }
        guard::Seen in; in.map = m.view; in.pose.t_ns = now; in.pose.epoch = 1; in.pose.v = float(v); in.pose.w = 0.3f;
        in.tracks.t_ns = now; in.tracks.epoch = 1; in.views.n = 1; in.views.v[0] = {0, 0, float(kPi), now - 60'000'000, true};
        for (uint32_t i = 0; i < 24; ++i) {
            const double y = (i % 2 ? -1 : 1) * uni(1.7, 3.0), a = uni(-0.2, 0.2);
            Track t = person(uni(-2, 5), y, 1.2 * std::cos(a), 1.2 * std::sin(a) * 0.3, 0.05); t.sigma_v = 0.1f; t.id = i + 1;
            in.tracks.t[in.tracks.n++] = t;
        }
        Plan& p = in.plan; p.seq = 1; p.t_ns = now; p.epoch = 1; p.result = PlanResult::good;
        for (int i = 0; i < 30; ++i) { const double t = 0.1 * i, h = 0.3 * t; p.way[p.n_way++] = {float(t), float(v / 0.3 * std::sin(h)), float(v / 0.3 * (1 - std::cos(h))), float(h), float(v), 0.3f}; }
        p.n_stop = 2; p.stop[0] = {0, 0, 0, 0, 0, 0}; p.stop[1] = {1, 0, 0, 0, 0, 0};

        guard::ChairGuard warm;                                          // it has come to its speed, with nobody in the way
        for (int k = 200; k > 0; --k) { guard::Seen then = in; const uint64_t at = now - uint64_t(k) * 20'000'000ull; then.pose.t_ns = then.tracks.t_ns = then.plan.t_ns = at; then.map.t_ns = then.views.v[0].t_ns = at - 60'000'000; (void)warm.step(at, then, false); }
        if (ahead) in.tracks.t[0] = person(0.95 + v * v / 2 + 0.14 * v + 0.35, 0.3, 0, 0, 0.05);
        std::printf("%.1f m/s, %s\n", v, ahead ? "somebody in the way" : "the way free");
        guard::LastCheck c; for (int k = 5; k > 0; --k) c.sent(now - uint64_t(k) * 20'000'000ull, float(v), 0.3f);
        std::vector<double> t; int ok = 0;
        for (int i = 0; i < n; ++i) { const double a = us(); const auto q = c.look(now, in.pose, in.map, in.tracks, in.nears, float(v), 0.3f); t.push_back(us() - a); ok += q.result == CheckResult::passed; }
        say("  one look", t, ok);
        t.clear(); ok = 0; float share = 0, fast = 0;
        for (int i = 0; i < n; ++i) {
            guard::ChairGuard g = warm;
            const double a = us(); const auto o = g.step(now, in, false); t.push_back(us() - a); ok += o.share == 1; share = o.share; fast = o.asked_v;
        }
        say("  one step: follow, faults, check", t, ok); std::printf("    asked %.2f m/s, %.0f %% of it passed\n", double(fast), 100 * double(share));
    }
}
