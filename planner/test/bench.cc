// bench: random drawn worlds with people, driven by the planner; the time of each step and whether the chair ever touched anything by its own driving.
//   bench [worlds] [no-solver] [seed]
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <random>

#include "planner/test/world.hh"

using namespace world;

namespace {
uint64_t own_time() { timespec t{}; clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t); return uint64_t(t.tv_sec) * 1000000000ull + uint64_t(t.tv_nsec); }
double of(std::vector<float>& v, double part) { if (v.empty()) return 0; const size_t k = std::min(v.size() - 1, size_t(part * v.size())); std::nth_element(v.begin(), v.begin() + k, v.end()); return v[k]; }
}  // namespace

int main(int argc, char** argv) {
    const int worlds = argc > 1 ? std::atoi(argv[1]) : 60;
    planner::Settings set;
    set.watch = own_time;                       // the time this thread has worked: other programs on the machine do not count
    set.solve = !(argc > 2 && !std::strcmp(argv[2], "no-solver"));
    std::mt19937 g(argc > 3 ? std::atoi(argv[3]) : 1);
    const auto u = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
    std::vector<float> all, guess, solver; std::vector<int> result(16);
    int arrived = 0, hits = 0, walls = 0, roads = 0, steps = 0, solved = 0, tried = 0, late = 0, jumps = 0; double rough = 0, rough_n = 0;
    for (int k = 0; k < worlds; ++k) {
        World w;
        const double wide = u(1.6, 5.0); const bool road_right = g() % 2;
        std::vector<std::array<double, 3>> poles;
        for (int i = int(u(0, 5)); i > 0; --i) poles.push_back({u(2.5, 11), u(-wide / 2, wide / 2), u(0.08, 0.35)});
        w.ground = [&](double x, double y) {
            if (y > wide / 2) return wall();
            if (y < -wide / 2) return road_right ? road() : wall();
            for (const auto& p : poles) if (std::hypot(x - p[0], y - p[1]) < p[2]) return wall();
            return Cell{};
        };
        const int n = int(u(0, 9));
        for (int i = 0; i < n; ++i) {
            const double v = g() % 4 ? u(0.5, 1.5) * (g() % 2 ? 1 : -1) : 0;
            w.people.push_back({u(2.5, 14), u(-wide / 2 + 0.3, wide / 2 - 0.3), v, v ? u(-0.05, 0.05) : 0, uint32_t(i + 1)});
        }
        w.at(0, u(-0.2, 0.2), u(-0.4, 0.4)); w.to(12, u(-0.3, 0.3));
        planner::Planner p(set);
        double was_w = 0;
        for (int i = 0; i < 300; ++i) {
            // people walk round the chair at the last moment, as people do
            for (Person& o : w.people) { const double dx = w.pose.p.x + 0.34 - o.x, dy = w.pose.p.y - o.y; if (o.vx * dx > 0 && std::abs(dx) < 1.7 && std::abs(dy) < 0.75) o.y += (dy > 0 ? -0.06 : 0.06); }
            w.step(p);
            const auto& t = p.trace();
            ++steps; all.push_back(w.plan.solve_ms); guess.push_back(t.guess_ms);
            if (t.solver_ms > 0) { ++tried; solved += t.solved; solver.push_back(t.solver_ms); if (!t.solved) ++result[std::min(15, std::max(0, t.solver_status + 1))]; }
            late += w.plan.result == chair::PlanResult::late;
            rough += std::abs(w.pose.w - was_w); ++rough_n; jumps += std::abs(w.pose.w - was_w) > 0.2; was_w = w.pose.w;
            const double c = std::cos(w.pose.p.heading), s = std::sin(w.pose.p.heading);
            for (const Person& o : w.people) {
                const double dx = o.x - w.pose.p.x, dy = o.y - w.pose.p.y, a = dx * c + dy * s, b = -dx * s + dy * c, e = a - std::min(num::hull_front, std::max(-num::hull_rear, a)), f = b - std::min(num::hull_side, std::max(-num::hull_side, b));
                if (w.pose.v > 0.05f && std::hypot(e, f) < 0.25 && e > 0) { ++hits; break; }          // it drives at them
            }
            if (std::abs(w.pose.v) > 0.02) {
                walls += w.room([](const Cell& q) { return q.cls == Cls::wall; }) < 0.005;
                roads += w.room([](const Cell& q) { return q.cls == Cls::floor && q.use == Use::road; }) < 0.05;
            }
            if (t.why == planner::Why::arrived && w.pose.v == 0) { ++arrived; break; }
        }
    }
    std::printf("%d worlds, %d arrived; %d steps; steps in which it drove at a person %d, touched a thing %d, came under 0.05 m to a road %d\n", worlds, arrived, steps, hits, walls, roads);
    std::printf("ms a step: median %.2f, 99%% %.2f, worst %.2f | until the candidate: %.2f, %.2f, %.2f | solver: %.2f, %.2f, %.2f\n", of(all, .5), of(all, .99), of(all, 1), of(guess, .5), of(guess, .99), of(guess, 1),
                of(solver, .5), of(solver, .99), of(solver, 1));
    std::printf("solver: %d tried, %d taken, %d late steps; not taken by status (-1 ..):", tried, solved, late);
    for (int r : result) std::printf(" %d", r);
    std::printf("\nturning changes %.4f rad/s a step, %d over 0.2\n", rough / rough_n, jumps);
}
