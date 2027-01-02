// ChairPlanner: a thin layer over planner::Planner (planner/planner.hh, tested without Theia). Every message only replaces what was known;
// the tick plans. What does not come grows old, and old is a plan with nothing but the way to stop.
#include "lib/ChairPlanner.hh"

#include <chrono>
#include <cstdio>
#include <cstring>

#include "TimerService.hh"
#include "chair/convert.hh"
#include "chair/numbers.hh"

namespace ara::planner {

namespace {
constexpr uint32_t kTickMs = 100;
const char* const kWhy[] = {"on its way", "no fresh permission", "a permission from before", "asked to stand", "no goal", "arrived", "no pose", "no map", "no tracks",
                            "the way was not looked at lately", "no way", "a person", "it still rolls", "too late", "no room", "looks for a manoeuvre"};
static_assert(sizeof(kWhy) / sizeof(*kWhy) == size_t(::planner::Why::searching) + 1, "a word for each");
static_assert(int(::planner::Why::searching) == int(system_planner_PlannerWhy_PlannerWhy_PLANNER_WHY_SEARCHING) &&
              int(::planner::Why::late) == int(system_planner_PlannerWhy_PlannerWhy_PLANNER_WHY_LATE), "the core's reasons are the message's");

uint64_t now_ns() {                                       // CLOCK_MONOTONIC, as every *_ns in system.drive
    return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}

void step(ChairPlanner& node, ChairPlannerState& s) {
    const uint64_t now = now_ns();
    s.core->step(now, s.pose, s.map, s.tracks, s.permit, s.plan);
    const double took = 1e-6 * double(now_ns() - now);     // by the wall: what the others of this machine took counts, too
    s.plan.solve_ms = float(took);
    if (took > 1e3 * ::chair::num::solve_time_max) s.core->too_late(s.plan);
    node.broadcast_plan_out_plan(::chair::to(s.plan));     // first: the follower waits for it
    const ::planner::Trace& t = s.core->trace();
    PlannerState m{};
    m.seq = s.plan.seq; m.t_ns = now; m.why = static_cast<decltype(m.why)>(static_cast<int>(t.why));
    m.manoeuvres = t.manoeuvres; m.has_solver = s.core->has_solver(); m.solved = t.solved; m.guess_ms = t.guess_ms; m.solver_ms = t.solver_ms;
    m.iterations = uint32_t(t.iterations); m.person = t.person; m.pace = t.pace; m.maps_lost = s.maps_lost;
    node.broadcast_state_out_state(m);
    if (int(t.why) != s.shown) { s.shown = int(t.why); std::fprintf(stderr, "[%s] %s\n", ChairPlanner::kNodeName, kWhy[s.shown]); }
}
}  // namespace

void ChairPlanner::init(ChairPlannerState& s) {
    ::planner::Settings set;
    set.watch = now_ns;                                    // for what it says of itself
    s.core = std::make_unique<::planner::Planner>(set);
    if (!s.core->has_solver()) std::fprintf(stderr, "[%s] built without its solver: it drives the first guess's way\n", kNodeName);
    pg_join<PoseOdom>();
    pg_join<GroundMapHeader>();
    pg_join<TrackSet>();
    pg_join<DrivePermit>();
    pg_join<GuardState>();
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void ChairPlanner::handle_info(const char* info, ChairPlannerState& s) {
    if (!info || std::strcmp(info, "tick") != 0) return;
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
    step(*this, s);
}

void ChairPlanner::handle_cast(const PoseOdom& m, ChairPlannerState& s) { s.pose = ::chair::from(m); }

void ChairPlanner::handle_cast(const GroundMapHeader& m, ChairPlannerState& s) {
    // Cells that are not there, or not whole: the last map stays, and grows old.
    if (!s.shelf->take(m.seq, m.t_ns, m.chunk_bytes, s.next.data())) { ++s.maps_lost; return; }
    const ::chair::MapView map = ::chair::from(m, s.next.data(), m.chunk_bytes);
    if (!map.valid()) { ++s.maps_lost; return; }
    s.cells.swap(s.next); s.map = map;                     // the vectors' memory stays where it is
}

void ChairPlanner::handle_cast(const TrackSet& m, ChairPlannerState& s) { s.tracks = ::chair::from(m); }
void ChairPlanner::handle_cast(const DrivePermit& m, ChairPlannerState& s) { s.permit = ::chair::from(m); }
void ChairPlanner::handle_cast(const GuardState& m, ChairPlannerState& s) { s.core->guard_lets(m.v_max); }

}  // namespace ara::planner
