// timing: how long one step takes, by what it has to do; for the machine it is run on. Drawn worlds, a step is a scene; no solver.
//   timing [scenes of each kind] [seed]       the thread's own time, and by the wall clock what it waited for others
#include <sys/resource.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <random>

#include "planner/test/world.hh"

using namespace world;

namespace {
double ms(clockid_t c) { timespec t{}; clock_gettime(c, &t); return 1e3 * double(t.tv_sec) + 1e-6 * double(t.tv_nsec); }
double of(std::vector<double>& v, double part) { if (v.empty()) return 0; const size_t k = std::min(v.size() - 1, size_t(part * double(v.size()))); std::nth_element(v.begin(), v.begin() + long(k), v.end()); return v[k]; }
}  // namespace

int main(int argc, char** argv) {
    const size_t most = argc > 1 ? size_t(std::atoi(argv[1])) : 2000;
    std::mt19937 g(argc > 2 ? unsigned(std::atoi(argv[2])) : 1);
    const auto u = [&](double a, double b) { return std::uniform_real_distribution<double>(a, b)(g); };
    const char* const kinds[] = {"alone, a few things", "up to 8 people", "20 to 32 people", "parking", "a tight corner", "no way in", "up to 12 who cross"};
    std::printf("%-22s %7s | %6s %6s %6s ms of its own | %6s ms by the wall | %6s over 50, %s over 100\n", "", "scenes", "median", "99%", "worst", "worst", "wall", "wall");
    std::vector<double> search;
    for (int kind = 0; kind < 7; ++kind) {
        std::vector<double> own, wall_;
        for (int k = 0; own.size() < most; ++k) {
            World w; planner::Planner p;
            const double wide = u(kind == 2 ? 3.5 : 1.8, 6.0);
            std::vector<std::array<double, 3>> poles;
            if (kind < 3) {
                for (int i = int(u(0, 5)); i > 0; --i) poles.push_back({u(2.5, 11), u(-wide / 2, wide / 2), u(0.08, 0.35)});
                w.ground = [wide, poles](double x, double y) {
                    if (std::abs(y) > wide / 2) return wall();
                    for (const auto& q : poles) if (std::hypot(x - q[0], y - q[1]) < q[2]) return wall();
                    return Cell{};
                };
                const int n = kind == 0 ? 0 : kind == 1 ? int(u(1, 9)) : int(u(20, 33));
                for (int i = 0; i < n; ++i) { const double v = g() % 4 ? u(0.5, 1.5) * (g() % 2 ? 1 : -1) : 0; w.people.push_back({u(2, 14), u(-wide / 2 + 0.3, wide / 2 - 0.3), v, v ? u(-0.1, 0.1) : 0, uint32_t(i + 1)}); }
                w.at(0, 0, u(-0.3, 0.3)); w.to(12, 0);
            } else if (kind == 6) {
                w.ground = [](double, double y) { return std::abs(y) > 5 ? wall() : Cell{}; };
                w.at(0, 0, 0, 0.6); w.to(12, 0);
                for (int i = int(u(1, 13)); i > 0; --i) {
                    const double in = u(1, 7), v = u(0.5, 1.2), to = u(40, 110) / 57.3, side = g() % 2 ? 1 : -1, x = v * std::cos(to), y = -side * v * std::sin(to);
                    w.people.push_back({u(0.5, 7) - x * in, -y * in, x, y, uint32_t(i)});
                }
            } else if (kind == 4) {
                const double narrow = u(1.3, 1.8);
                w.ground = [narrow](double x, double y) { return (std::abs(y) < narrow / 2 && x < 5 + narrow / 2) || (std::abs(x - 5) < narrow / 2 && y > -narrow / 2) ? Cell{} : wall(); };
                w.at(2, u(-0.1, 0.1), 0); w.to(5, 5);
            } else {
                const int how = k % 3; const double deep = kind == 5 ? 1.3 : how == 2 ? u(2.0, 2.3) : 2.4;             // 5: the bay is not deep enough at all, or its mouth is shut
                const bool shut = kind == 5;
                w.ground = [=](double x, double y) {
                    const bool way = y > -1.6 && y < 0.95, in = how == 2 ? std::abs(x - 3.05) < 1.3 && y > 0 && y < (shut ? 2.0 : deep) : std::abs(x - 3.0) < 0.6 && y > 0 && y < 2.4;
                    return (way || in) && !(shut && y > 0.5 && y < 0.6 && std::abs(x - 3.0 + 0.4) > 0.3) ? Cell{} : wall();
                };
                const chair::Pose2 to[] = {{3.0, 1.35, chair::kPi / 2}, {3.0, 2.05, -chair::kPi / 2}, {2.7, 1.35, 0}};
                w.at(u(-0.3, 0.3), u(-0.4, 0), u(-0.1, 0.1)); w.permit.command = chair::Command::park; w.permit.has_goal = true; w.permit.goal = to[how];
            }
            int stood = 0;
            for (int i = 0; i < 400 && stood < 3; ++i) {
                w.look();
                const double a = ms(CLOCK_MONOTONIC), b = ms(CLOCK_THREAD_CPUTIME_ID);
                p.step(w.now, w.pose, w.map, w.tracks, w.permit, w.plan);
                const double c = ms(CLOCK_THREAD_CPUTIME_ID), d = ms(CLOCK_MONOTONIC);
                own.push_back(c - b); wall_.push_back(d - a);
                if (p.trace().why == planner::Why::searching) search.push_back(c - b);
                w.drive(p);
                stood = p.trace().why == planner::Why::arrived || p.trace().why == planner::Why::no_room ? stood + 1 : 0;
            }
        }
        const size_t n = own.size();
        std::printf("%-22s %7zu | %6.2f %6.2f %6.2f               | %6.2f                | %6ld, %ld\n", kinds[kind], n, of(own, .5), of(own, .99), of(own, 1), of(wall_, 1),
                    long(std::count_if(wall_.begin(), wall_.end(), [](double x) { return x > 50; })), long(std::count_if(wall_.begin(), wall_.end(), [](double x) { return x > 100; })));
        std::fflush(stdout);
    }
    rusage r{}; getrusage(RUSAGE_SELF, &r);
    std::printf("of these in a search: %zu, median %.2f, 99%% %.2f, worst %.2f ms; memory at most %.1f MB with this test\n", search.size(), of(search, .5), of(search, .99), of(search, 1), double(r.ru_maxrss) / 1024);
}
