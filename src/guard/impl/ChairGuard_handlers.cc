// ChairGuard: a thin layer over guard::ChairGuard (guard/chair_guard.hh, tested without Theia). Every message only replaces
// what was known; the tick decides. What does not come grows old, and old is a stop.
#include "lib/ChairGuard.hh"

#include <chrono>
#include <cstring>

#include "TimerService.hh"
#include "chair/convert.hh"

namespace ara::guard {

namespace {
constexpr uint32_t kTickMs = 20;
// The arbiter says its mode at every change and twice a second. Silent for longer: nobody says that the chair drives itself.
constexpr uint64_t kModeMs = 1500;

uint64_t now_ns() {                                       // CLOCK_MONOTONIC, as every *_ns in system.drive
    return uint64_t(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
}

::guard::Drives drives(const ChairGuardState& s, uint64_t now) { return now / 1000000 - s.mode_ms > kModeMs ? ::guard::Drives::unknown : s.drives; }

bool by_hand(const ChairGuardState& s, uint64_t now) {
    if (drives(s, now) != ::guard::Drives::self) return true;
    const bool heard = s.stick.link && s.stick.t_ns && now >= s.stick.t_ns && double(now - s.stick.t_ns) * 1e-9 <= ::chair::num::command_age_max;
    return heard && (s.stick.driver == ::chair::Driver::rider || s.stick.driver == ::chair::Driver::helper);
}

void step(ChairGuard& node, ChairGuardState& s) {
    const uint64_t now = now_ns();
    const ::guard::Ask ask = s.engage.step(now, s.seen.permit, drives(s, now));
    if (ask != ::guard::Ask::none) {
        WcRequestCast r{};
        r.kind = ask == ::guard::Ask::engage ? system_wc_WcRequestKind_WcRequestKind_WC_REQ_ENGAGE : system_wc_WcRequestKind_WcRequestKind_WC_REQ_DISENGAGE;
        std::snprintf(r.source, sizeof r.source, "chair_guard");
        node.broadcast_ask_out_ask(r);
        std::fprintf(stderr, "[%s] asks to %s, generation %u\n", ChairGuard::kNodeName, ask == ::guard::Ask::engage ? "engage" : "disengage", unsigned(s.seen.permit.generation));
    }
    const bool hand = by_hand(s, now);
    const ::guard::Out o = s.core.step(now, s.seen, hand);
    ++s.seq;
    // By hand, too: 0, which the arbiter's gate holds back. So there is a command from the first moment of AUTO on.
    WcProposal p{};
    p.ts_ms = now / 1000000; p.seq = s.seq; p.v = o.v; p.omega = o.w; p.traj_seq = s.seen.plan.seq; p.stale = o.on_way ? 0u : 2u;
    node.broadcast_prop_out_prop(p);
    node.broadcast_check_out_check(::chair::to(o.check, s.seq, now));
    GuardState g{};
    g.seq = s.seq; g.t_ns = now; g.fault = static_cast<decltype(g.fault)>(static_cast<int>(o.cap.fault)); g.v_max = o.cap.v;
    g.hand_over = o.cap.hand_over; g.self_driving = !hand; g.on_way = o.on_way; g.share = o.share; g.plan_seq = s.seen.plan.seq; g.maps_lost = s.maps_lost;
    g.asked = s.engage.on(); g.ended_generation = s.engage.ended();
    node.broadcast_state_out_state(g);
    const int fault = hand ? 0 : int(o.cap.fault);
    if (fault != s.shown) {
        s.shown = fault;
        std::fprintf(stderr, "[%s] %s: %.1f m/s%s\n", ChairGuard::kNodeName, ::guard::to_string(::guard::Fault(fault)), double(o.cap.v), o.cap.hand_over ? ", a person must take over" : "");
    }
}
static_assert(int(::guard::Fault::way_unseen) == int(system_guard_GuardFault_GuardFault_GUARD_FAULT_WAY_UNSEEN), "the core's faults are the message's");
}  // namespace

void ChairGuard::init(ChairGuardState&) {
    pg_join<PoseOdom>();
    pg_join<GroundMapHeader>();
    pg_join<TrackSet>();
    pg_join<NearSet>();
    pg_join<StickState>();
    pg_join<DrivePlan>();
    pg_join<DrivePermit>();
    pg_join<WcModeState>();
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void ChairGuard::handle_info(const char* info, ChairGuardState& s) {
    if (!info || std::strcmp(info, "tick") != 0) return;
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
    step(*this, s);
}

void ChairGuard::handle_cast(const PoseOdom& m, ChairGuardState& s) { s.seen.pose = ::chair::from(m); }

void ChairGuard::handle_cast(const GroundMapHeader& m, ChairGuardState& s) {
    // The ages of the views are news even when the cells are gone.
    auto& v = s.seen.views; v.n = std::min<uint32_t>(m.views_count, v.v.size());
    for (uint32_t i = 0; i < v.n; ++i) v.v[i] = {m.views[i].camera, m.views[i].yaw, m.views[i].half_fov, m.views[i].t_ns, m.views[i].ok};
    // Cells that are not there, or not whole: the last map stays, and grows old.
    if (!s.shelf->take(m.seq, m.t_ns, m.chunk_bytes, s.next.data())) { ++s.maps_lost; return; }
    const ::chair::MapView map = ::chair::from(m, s.next.data(), m.chunk_bytes);
    if (!map.valid()) { ++s.maps_lost; return; }
    s.cells.swap(s.next); s.seen.map = map;
}

void ChairGuard::handle_cast(const TrackSet& m, ChairGuardState& s) { s.seen.tracks = ::chair::from(m); }
void ChairGuard::handle_cast(const NearSet& m, ChairGuardState& s) { s.seen.nears = ::chair::from(m); }
void ChairGuard::handle_cast(const StickState& m, ChairGuardState& s) { s.stick = ::chair::from(m); }
void ChairGuard::handle_cast(const DrivePlan& m, ChairGuardState& s) { s.seen.plan = ::chair::from(m); }
void ChairGuard::handle_cast(const DrivePermit& m, ChairGuardState& s) { s.seen.permit = ::chair::from(m); }

void ChairGuard::handle_cast(const WcModeState& m, ChairGuardState& s) {
    s.drives = m.mode == system_wc_WcMode_WcMode_WC_AUTO ? ::guard::Drives::self : m.mode == system_wc_WcMode_WcMode_WC_ENGAGING ? ::guard::Drives::begins : ::guard::Drives::no;
    s.mode_ms = now_ns() / 1000000;
}

}  // namespace ara::guard
