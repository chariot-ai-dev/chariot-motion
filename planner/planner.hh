// planner.hh: the chair's planner (CH-DES-010). From the pose, the ground map, the tracks and the rules' permission to a way with
// speeds for the next seconds, AND ALWAYS a way to come to rest.
//
// No Theia, no protobuf, no I/O; nothing is allocated after construction, nothing is thrown. Time comes in as now_ns. No clock decides
// anything in here: the work of a step is bounded by counting it (looks of the search, evaluations of the solver), so the same input gives the same plan
// on any machine, however busy. Who runs it holds a watch to it, and calls too_late() when solve_time_max has passed.
//
//   planner::Planner p;
//   p.step(now_ns, pose, map, tracks, permit, plan);      // ten times a second
//
// out.result: good: `way` may be driven. stop: nothing is to be driven (no permission, arrived, something old, no way free): only `stop` is valid
//             and n_way is 0. late, fail: the same, because the time was up (too_late) or something went wrong inside.
// out.stop is valid whatever the input was. It begins at the pose predicted to now_ns. If there is a way, it leads along that way.
// Points are of base_link (the rear axle's middle) in odom; t counts from out.t_ns = now_ns.
#pragma once
#include <array>
#include <cstdint>
#include <memory>

#include "chair/chair.hh"

namespace planner {

// How likely each motion of a person is, by track: on as now, a step to their left, to their right, stops. Optional: without it
// the planner keeps its own filter for each track. It is to come from tracks::Tracker.
struct Modes {
    struct One { uint32_t id = 0; std::array<float, 4> p{}; };
    uint32_t n = 0;
    std::array<One, 32> m{};
};

enum class Why : uint8_t { none, permit, old_generation, asked, no_goal, arrived, pose, map, tracks, view_old, no_way, person, speed, late, no_room, searching };

struct Settings {
    bool share = true;                          // the way shared with people; false: straight along the line
    bool solve = true;                          // the optimal-control stage, if the solver is built in
    // Slower in time beside people who come up by themselves, too, as the rules then ask for it: under 0.30 m slow, under 0.20 m creep, whoever closes the gap; and
    // what the rules allow less because of a person is reached with decel_sure. A proposal: off.
    bool comes = false;
    uint32_t uses = 1u << uint32_t(chair::Use::sidewalk);      // ground uses it may drive on by itself, bit = chair::Use
    uint64_t (*watch)() = nullptr;              // ns: only to say in Trace and Plan::solve_ms what took how long; null: they stay 0
};

struct Trace {                                  // of the last step, for the log and the tests
    Why why = Why::none;
    bool solved = false, manoeuvres = false;    // the way is the solver's; it is a manoeuvre's
    int solver_status = -1, iterations = 0;
    float guess_ms = 0, solver_ms = 0;          // until the candidate; in the solver
    float pace = 0;                             // m/s, chosen by the sharing
    uint32_t person = 0;                        // track it makes room for, 0: none
};

class Planner {
public:
    explicit Planner(const Settings& = {});
    ~Planner();
    Planner(const Planner&) = delete;
    Planner& operator=(const Planner&) = delete;

    void step(uint64_t now_ns, const chair::PoseAt&, const chair::MapView&, const chair::Tracks&, const chair::Permit&, chair::Plan& out);
    void step(uint64_t now_ns, const chair::PoseAt&, const chair::MapView&, const chair::Tracks&, const chair::Permit&, const Modes*, chair::Plan& out);
    // What the guard before the wheels lets through now, m/s (system.guard GuardState v_max): it cuts every command to that, whatever is planned, so the way is
    // planned for no more. Only ever slower than the permission. The last word stays until the next; never said: the permission alone, as the guard cuts all the same.
    // Nothing, or nonsense: it stands now, and how fast it may go after that is not known: slow.
    void guard_lets(float v_max);
    // That step took too long: of its plan only the way to stop is left, and it says so. The next step goes on as if nothing had been.
    void too_late(chair::Plan& out);
    const Trace& trace() const;
    bool has_solver() const;                    // the optimal-control stage is built in
    void forget();                              // what it remembers of people and of its last plan

private:
    struct Inside;
    std::unique_ptr<Inside> in_;
};

}  // namespace planner
