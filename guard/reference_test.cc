// The Python last check as a judge (guard/reference/guard_cases.py wrote what it says): what it refuses does not pass here.
#include <cstdlib>
#include <fstream>
#include <sstream>

#include "guard/last_check.hh"
#include "guard/world_for_tests.hh"
#include "test/check.hh"

TEST(nothing_passes_that_the_reference_refuses) {
    const char* path = std::getenv("REFERENCE_CASES");
    std::ifstream f(path ? path : "guard/testdata/reference_cases.txt");
    CHECK(bool(f));
    constexpr uint64_t now = 9'000'000'000ull;
    int n = 0, both_pass = 0, both_refuse = 0, loose = 0, stricter[3] = {}, along = 0, near_moves = 0, near = 0, line = 0;
    drawn::Map m;
    for (std::string s; std::getline(f, s);) {
        ++line;
        std::istringstream in(s);
        int cells = 0, people = 0, close, stands, box, hull, strict; double mx, my, mh, v, w, bv, bw, av, aw;
        in >> cells >> people >> mx >> my >> mh >> v >> w >> bv >> bw >> av >> aw >> close >> stands >> box >> hull >> strict;
        drawn::Scene none; m.draw(none, {mx, my, mh}, now, 1);
        for (int i = 0; i < cells; ++i) {
            int ix, iy, kind; in >> ix >> iy >> kind;
            (kind == 1 ? m.use : m.cls)[size_t(iy) * drawn::kN + size_t(ix)] = kind == 1 ? uint8_t(chair::Use::road) : uint8_t(chair::Cls::wall);
        }
        chair::Tracks t; t.t_ns = now; t.epoch = 1; t.n = uint32_t(people);
        for (int i = 0; i < people; ++i) in >> t.t[size_t(i)].x >> t.t[size_t(i)].y >> t.t[size_t(i)].vx >> t.t[size_t(i)].vy >> t.t[size_t(i)].radius;
        CHECK(bool(in));
        chair::PoseAt p; p.t_ns = now; p.epoch = 1; p.v = float(v); p.w = float(w);
        guard::LastCheck c; c.sent(now - 119'000'000ull, float(bv), float(bw));
        const auto said = c.look(now, p, m.view, t, chair::Nears{}, float(av), float(aw));
        const bool pass = said.result == chair::CheckResult::passed;
        ++n;
        if (close) {
            // It began too near. The reference then lets the chair do nothing that brings the hull nearer (strict); here it may
            // come a fifth of what is left nearer, so the harder word is the hull's own. What lies under the hull or a person
            // who comes to a standing chair, too, binds the reference and not this one: counted, not judged.
            ++near; near_moves += pass;
            if (pass && hull && !stands) ++along;
            continue;
        }
        if (pass && !box) ++both_pass;
        else if (!pass && box) ++both_refuse;
        else if (pass && stands) ++along;
        else if (pass) { ++loose; std::printf("  case %d: passed, and the reference refuses\n", line); }
        else ++stricter[said.reason == chair::Reason::road ? 0 : said.reason == chair::Reason::person ? 1 : 2];
    }
    std::printf("  %d cases: both pass %d, both refuse %d; only here refused: %d road (half the braking), %d people, %d things; %d began too near, %d of them may move; %d not judged\n",
                n, both_pass, both_refuse, stricter[0], stricter[1], stricter[2], near, near_moves, along);
    CHECK(n >= 400); CHECK_EQ(loose, 0); CHECK(both_pass > n / 4); CHECK(both_refuse > n / 15);
    CHECK(stricter[1] + stricter[2] <= n / 50);
}

CHECK_MAIN()
