// No program of this repository keeps its own value of a number the chair has one table for: chair/numbers.hh.
// Two judges: what the programs begin with is the table's; and no source gives a figure to one of the table's names, or to a name
// that means the same here. The files to read are the arguments.
#include "chair/numbers.hh"

#include <fstream>
#include <sstream>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include "guard/last_check.hh"
#include "nina_control/nina_control.hh"
#include "test/check.hh"
#include "wc/wc_core.hh"
#include "wc/wc_grid.hh"

namespace num = chair::num;
namespace {
std::vector<std::string> g_files;

// Every figure given to one of the names: "name = 0.7", "name{0.7}", "name : float = 0.7", "f64("name", 0.7)". 0 is no value but none yet.
int own_figures(std::istream& in, const std::set<std::string>& names, const std::string& file) {
    static const std::regex given(R"re((\w+)"?\s*(?::\s*\w+\s*=|=|\{|,)\s*(-?(?:\d+\.?\d*|\.\d+))f?\b)re");
    int n = 0, at = 0;
    for (std::string line; std::getline(in, line);) {
        ++at; if (line.find("a car's") != std::string::npos) continue;      // said so in its line
        line = line.substr(0, line.find("//"));
        for (std::sregex_iterator m(line.begin(), line.end(), given), end; m != end; ++m)
            if (names.count((*m)[1]) && std::stod((*m)[2]) != 0) { ++n; if (!file.empty()) std::printf("  its own number: %s:%d: %s\n", file.c_str(), at, m->str().c_str()); }
    }
    return n;
}

// The names of the table; one that is gone does not compile. Of a new one the table's file would have to tell, and it is not exported.
// Without wheelbase: here that is pure pursuit's, a car's, and for the chair a bicycle that is only thought of.
#define NAMES(X) \
    X(speed_max) X(speed_start) X(speed_slow) X(speed_creep) X(speed_back) X(turn_max) X(accel_max) X(decel_comfort) X(decel_sure) \
    X(brake_delay) X(turn_accel_max) X(turn_radius_min) X(box_front) X(box_rear) X(box_side) X(hull_front) X(hull_rear) \
    X(hull_side) X(caster_x) X(caster_y) X(caster_swing) X(park_room) X(plan_spare) X(track) X(person_slow) X(person_creep) \
    X(person_stop) X(road_slow) X(road_creep) X(road_stop) X(thing_slow) X(thing_creep) X(thing_stop) X(better_hold) X(step_self) \
    X(step_rider) X(head_height) X(head_room) X(stand_to_brake) X(stand_to_brake_people) X(hold_to_self) X(command_age_max) X(permit_age_max) \
    X(plan_age_max) X(solve_time_max) X(pose_age_max) X(view_age_front) X(view_age_other) X(view_age_stop)
std::set<std::string> names() {
    std::set<std::string> s{"v_max", "w_max", "v_reverse_max", "decel_max", "v_cruise", "comfort_decel", "stop_decel", "stale_soft", "yaw_accel", "box_f", "box_r", "box_half"};
#define X(name) static_assert(num::name >= 0, ""); s.insert(#name);
    NAMES(X)
#undef X
    return s;
}
}  // namespace

TEST(what_the_programs_begin_with_is_the_tables) {
    const nina_control::UnicycleParams c; CHECK_EQ(c.v_max, num::speed_max); CHECK_EQ(c.v_reverse_max, num::speed_back); CHECK_EQ(c.w_max, num::turn_max);
    CHECK_EQ(c.accel_max, num::accel_max); CHECK_EQ(c.decel_max, num::decel_comfort); CHECK_EQ(c.yaw_accel, num::turn_accel_max);
    CHECK_EQ(wc::TrajGenParams{}.v_cruise, num::speed_start); CHECK_EQ(wc::GridParams{}.decel, num::decel_comfort);
}

TEST(no_source_gives_a_figure_to_a_name_of_the_table) {
    CHECK(g_files.size() > 10); const auto all = names(); CHECK(all.size() > 50);      // else it has read nothing
    for (size_t i = 0; i < g_files.size(); ++i) { std::ifstream in(g_files[i]); CHECK(bool(in)); CHECK_EQ(own_figures(in, all, g_files[i]), 0); }
}

TEST(the_reader_finds_them) {
    const auto all = names();
    for (const char* bad : {"double decel_sure = 1.0;", "float brake_delay{0.1f};", "x = cfg.f64(\"v_cruise\", 0.8);", "  stop_decel : float = 0.7", "constexpr double person_stop = .2;"}) {
        std::istringstream in(bad); CHECK_EQ(own_figures(in, all, ""), 1);
    }
    for (const char* good : {"double decel_sure = num::decel_sure;", "float v_max = 0;", "// brake_delay = 0.1", "double mine = 0.3;"}) {
        std::istringstream in(good); CHECK_EQ(own_figures(in, all, ""), 0);
    }
}

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) g_files.push_back(argv[i]);
    return check::run();
}
