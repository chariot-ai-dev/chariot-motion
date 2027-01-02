// The sharing of the way against the reference in Python: test/data/share_scenes.txt, written by tools/make_scenes.py (which says what the lines
// mean). Another file can be given: share_test FILE.
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <sstream>

#include "planner/share.hh"
#include "test/check.hh"

namespace {
const char* file = "planner/test/data/share_scenes.txt";

struct Street : planner::Field {
    double width = 2;
    std::vector<std::array<double, 3>> things;
    void row(double x, double y, double dx, double dy, int n, double* out) const override {
        for (int i = 0; i < n; ++i) {
            const double a = x + i * dx, b = y + i * dy;
            out[i] = width / 2 - std::abs(b);
            for (const auto& t : things) out[i] = std::min(out[i], std::hypot(a - t[0], b - t[1]) - t[2]);
        }
    }
};
}  // namespace

TEST(as_the_reference) {
    std::ifstream in(file);
    CHECK(in.good());
    std::unique_ptr<planner::Share> share;
    Street street;
    std::string line, name;
    std::vector<planner::Share::Point> way;
    std::vector<planner::Mover> movers;
    planner::Share::Out out;
    double dt = 0, x = 0, y = 0, h = 0, v = 0, wish = 0, worst_way = 0, worst_gives = 0, ms = 0, most = 0;
    bool many = false;                          // more people than chair::Tracks holds: not to be compared, nor what comes after in that series
    int calls = 0, left_out = 0, other_pace = 0, other_way = 0, other_who = 0, n_line = 0, n_movers = 0;
    while (std::getline(in, line)) {
        std::istringstream s(line);
        std::string what;
        s >> what;
        if (what == "series") {
            int n = 0;
            s >> name >> street.width >> n;
            street.things.assign(n, {});
            many = false;
            for (auto& t : street.things) s >> t[0] >> t[1] >> t[2];
            share = std::make_unique<planner::Share>(0.32, 0.848, 0.159);
        } else if (what == "c") {
            s >> dt >> x >> y >> h >> v >> wish >> n_line >> n_movers;
            movers.clear();
        } else if (what == "l") {
            way.assign(n_line, {});
            for (auto& p : way) s >> p.x >> p.y;
        } else if (what == "m") {
            planner::Mover m;
            s >> m.x >> m.y >> m.vx >> m.vy >> m.half >> m.wheels;
            movers.push_back(m);
        } else if (what == "o") {
            double factor, touch; int who, n, people;
            s >> factor >> who >> touch >> n >> people;
            CHECK_EQ(int(movers.size()), n_movers);
            many = many || n_movers > planner::Share::kMost;
            if (many) { ++left_out; continue; }
            const auto t = std::chrono::steady_clock::now();
            CHECK(share->plan(way.data(), n_line, x, y, h, v, wish, street, movers.data(), n_movers, dt, out));
            const double took = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t).count();
            ms += took; most = std::max(most, took);
            ++calls;
            if (std::abs(out.factor - factor) > 1e-9) { ++other_pace; std::printf("  %s call %d: pace %g, the reference %g\n", name.c_str(), calls, out.factor, factor); }
            if (out.person != who) ++other_who;
            if (out.n != n || std::abs(out.touch - touch) > 2e-3) ++other_way;
        } else if (many) {
        } else if (what == "w") {
            double a, b, far = 0;
            for (int i = 0; i < out.n && s >> a >> b; i += 3) far = std::max(far, std::hypot(out.way[i].x - a, out.way[i].y - b));
            worst_way = std::max(worst_way, far);
            if (far > 2e-3) { ++other_way; std::printf("  %s call %d: the way is %.3f m off\n", name.c_str(), calls, far); }
        } else if (what == "g") {
            double g;
            for (int i = 0; s >> g; ++i) worst_gives = std::max(worst_gives, std::abs(g - share->gives(i)));
        }
    }
    std::printf("  %d calls: %d other paces, %d other ways (most %.4f m), %d other persons, belief off by %.5f; %.2f ms a call, most %.2f\n", calls, other_pace,
                other_way, worst_way, other_who, worst_gives, ms / calls, most);
    if (left_out) std::printf("  %d calls left out: more than %d people\n", left_out, planner::Share::kMost);
    CHECK(calls > 100);
    CHECK(other_pace == 0);
    CHECK(other_way == 0);
    CHECK(other_who == 0);
    CHECK(worst_gives < 1e-3);
}

int main(int argc, char** argv) {
    if (argc > 1) file = argv[1];
    for (auto& c : check::cases()) c.fn();
    std::printf("%d failures\n", check::failures());
    return check::failures() ? 1 : 0;
}
