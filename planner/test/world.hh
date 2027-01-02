// A drawn world for the tests and the bench: a map made from a rule, people who walk straight on, and a chair that drives exactly what the plan says.
#pragma once
#include <cmath>
#include <functional>
#include <vector>

#include "chair/chair.hh"
#include "chair/numbers.hh"
#include "planner/planner.hh"

namespace world {
using chair::Cls;
using chair::Use;
namespace num = chair::num;
constexpr uint64_t kMs = 1000000;

struct Cell { Cls cls = Cls::floor; Use use = Use::sidewalk; uint8_t age = 1; };
inline Cell wall() { return {Cls::wall, Use::unknown, 1}; }
inline Cell road() { return {Cls::floor, Use::road, 1}; }
inline Cell unseen() { return {Cls::unknown, Use::unknown, 255}; }
struct Person { double x, y, vx, vy; uint32_t id; bool gives = false; };

struct World {
    std::function<Cell(double, double)> ground = [](double, double) { return Cell{}; };         // odom -> what is there
    std::vector<Person> people;
    chair::PoseAt pose;
    chair::Permit permit;
    chair::Plan plan;
    chair::Tracks tracks;
    chair::MapView map;
    uint64_t now = 1000000 * kMs;
    double size = 16;                           // m, the map's side
    std::vector<uint8_t> cls, use, age;
    double least_person = 1e9, least_thing = 1e9, least_edge = 1e9, fastest = 0;                 // of the real places, while it moves
    int goods = 0, stops = 0;
    bool late = false;                          // the next step takes too long

    World() {
        pose.epoch = 7; permit.command = chair::Command::go; permit.v_max = 1.5f; permit.generation = 1; permit.valid_ms = 500; permit.room = 0.3f;
    }
    void to(double x, double y, double h = 0) { permit.has_goal = true; permit.goal = {x, y, h}; }
    void at(double x, double y, double h, double v = 0, double w = 0) { pose.p = {x, y, h}; pose.v = float(v); pose.w = float(w); }
    void look() {
        pose.t_ns = now;
        permit.t_ns = now; ++permit.seq;
        const int n = int(size / 0.1);
        cls.resize(n * n); use.resize(n * n); age.resize(n * n);
        map = {}; map.t_ns = now - 60 * kMs; map.epoch = pose.epoch; map.pose = pose.p; map.res = 0.1f; map.nx = map.ny = n; map.x0 = map.y0 = float(-size / 2 + 0.05);
        const double c = std::cos(pose.p.heading), s = std::sin(pose.p.heading);
        for (int j = 0; j < n; ++j) for (int i = 0; i < n; ++i) {
            const double a = map.x0 + i * 0.1, b = map.y0 + j * 0.1;
            const Cell q = ground(pose.p.x + a * c - b * s, pose.p.y + a * s + b * c);
            cls[j * n + i] = uint8_t(q.cls); use[j * n + i] = uint8_t(q.use); age[j * n + i] = q.age;
        }
        map.cls = cls.data(); map.use = use.data(); map.age = age.data();
        tracks = {}; tracks.t_ns = now; tracks.epoch = pose.epoch;
        for (const Person& p : people) {
            if (tracks.n == 32) break;
            chair::Track& t = tracks.t[tracks.n++];
            t.id = p.id; t.kind = chair::TrackKind::person; t.x = float(p.x); t.y = float(p.y); t.vx = float(p.vx); t.vy = float(p.vy); t.radius = 0.25f; t.seen_ns = now; t.looks = 9;
            t.p_xx = t.p_yy = 0.0025f;
        }
    }
    // the chair's outline against the rule itself, every 2 cm round it
    void judge() {
        const double c = std::cos(pose.p.heading), s = std::sin(pose.p.heading);
        for (const Person& p : people) {
            const double dx = p.x - pose.p.x, dy = p.y - pose.p.y, a = dx * c + dy * s, b = -dx * s + dy * c;
            const double i = a - std::min(num::hull_front, std::max(-num::hull_rear, a)), j = b - std::min(num::hull_side, std::max(-num::hull_side, b));
            if (std::abs(pose.v) > 0.05) least_person = std::min(least_person, std::hypot(i, j) - 0.25);
        }
        fastest = std::max(fastest, std::abs(double(pose.v)));
    }
    // m from the outline to the nearest place for which the rule says `bad`, up to 0.5
    double room(const std::function<bool(const Cell&)>& bad) const {
        const double c = std::cos(pose.p.heading), s = std::sin(pose.p.heading);
        double least = 0.5;
        for (double a = -num::hull_rear - 0.5; a <= num::hull_front + 0.5; a += 0.03) for (double b = -num::hull_side - 0.5; b <= num::hull_side + 0.5; b += 0.03) {
            const double i = a - std::min(num::hull_front, std::max(-num::hull_rear, a)), j = b - std::min(num::hull_side, std::max(-num::hull_side, b)), d = std::hypot(i, j);
            if (d < least && bad(ground(pose.p.x + a * c - b * s, pose.p.y + a * s + b * c))) least = d;
        }
        return least;
    }
    // one step of the planner, and 0.1 s of driving what it says
    void step(planner::Planner& p) {
        look();
        p.step(now, pose, map, tracks, permit, plan);
        if (late) p.too_late(plan);
        drive(p);
    }
    void drive(planner::Planner&) {
        const bool go = plan.result == chair::PlanResult::good;
        go ? ++goods : ++stops;
        const chair::PlanPoint& q = go ? plan.way[1] : plan.stop[std::min<uint32_t>(1, plan.n_stop - 1)];
        pose.p = {q.x, q.y, q.heading}; pose.v = q.v; pose.w = q.w;
        for (Person& o : people) { o.x += 0.1 * o.vx; o.y += 0.1 * o.vy; }
        now += 100 * kMs;
        judge();
    }
};
}  // namespace world
