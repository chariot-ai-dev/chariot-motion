// WcArbiter: who drives. The only producer of MavDriveCmdFeed (the gate) and of the connector's
// requests; its rules are wc::Arbiter (wc/wc_core.hh, unit-tested).
#include "lib/WcArbiter.hh"

#include <cstring>

#include "ParamsConfig.hh"
#include "TimerService.hh"
#include "impl/mav_map.hh"
#include "impl/wc_util.hh"

namespace ara::wc {

namespace {
constexpr uint32_t kTickMs = 20;
const char* act_source = "wc.arbiter";
}  // namespace

void WcArbiter::init(WcArbiterState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    ::wc::ArbiterParams p;
    p.health_timeout_ms = cfg.u32("health_timeout_ms", uint32_t(p.health_timeout_ms));
    p.arm_timeout_ms = cfg.u32("arm_timeout_ms", uint32_t(p.arm_timeout_ms));
    s.arb = std::make_unique<::wc::Arbiter>(p);
    pg_join<WcProposal>();
    pg_join<WcRequestCast>();
    pg_join<MavHealth>();
    pg_join<MavState>();
    pg_join<MavEvent>();
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void WcArbiter::handle_info(const char* info, WcArbiterState& s) {
    if (!info || std::strcmp(info, "tick") != 0) return;
    const uint64_t now = mono_ms();
    s.arb->tick(now);
    ::wc::MavAct a;
    while (s.arb->next_action(&a)) {
        MavRequestCast r{};
        r.kind = static_cast<decltype(r.kind)>(static_cast<int>(a));
        r.mode = a == ::wc::MavAct::SET_HOLD ? 4u : 0u;
        put(r.source, act_source);
        broadcast_req_out_req(r);
    }
    const int m = static_cast<int>(s.arb->mode());
    if (m != s.last_mode || now - s.last_mode_ms >= 500) {
        if (m != s.last_mode)
            std::fprintf(stderr, "[%s] %s (%s)\n", kNodeName, ::wc::to_string(s.arb->mode()), s.arb->reason().c_str());
        s.last_mode = m; s.last_mode_ms = now;
        WcModeState st{};
        st.ts_ms = now; st.mode = static_cast<decltype(st.mode)>(m);
        put(st.name, ::wc::to_string(s.arb->mode())); put(st.reason, s.arb->reason().c_str());
        st.forwarded = s.forwarded;
        broadcast_mode_out_mode(st);
    }
    ::theia::runtime::send_after(::theia::runtime::process_timers(), kTickMs, *this, "tick");
}

void WcArbiter::handle_cast(const WcProposal& p, WcArbiterState& s) {
    if (!s.arb->forward()) return;                       // the gate: only in AUTO
    s.arb->on_command(p.v, p.omega, mono_ms());          // how long it has been told to stand: then the brake closes
    MavDriveCmd c{};
    c.ts_ms = mono_ms(); c.v = p.v; c.omega = p.omega; c.seq = ++s.cmd_seq;
    broadcast_cmd_out_cmd(c);
    ++s.forwarded;
}

void WcArbiter::handle_cast(const MavHealth& h, WcArbiterState& s) {
    s.arb->on_health(link_of(h.link), drive_of(h.drive), mono_ms());
}

void WcArbiter::handle_cast(const MavState& st, WcArbiterState& s) {
    s.arb->on_state(st.mode, st.armed, st.ekf_position_ok, mono_ms(), brake_of(st.parking_brake));
}

void WcArbiter::handle_cast(const MavEvent& e, WcArbiterState& s) {
    const ::wc::mav::Ev ev = event_of(e.kind);
    if (ev == ::wc::mav::Ev::REPLY) {                    // to one of our requests, or to somebody else's
        if (std::strcmp(e.text, act_source) == 0)
            s.arb->on_mav_reply(static_cast<::wc::MavAct>(e.code), e.name, mono_ms());
        return;
    }
    if (ev != ::wc::mav::Ev::OTHER) s.arb->on_event(ev, mono_ms());
}

void WcArbiter::handle_cast(const WcRequestCast& m, WcArbiterState& s) {
    if (m.kind != system_wc_WcRequestKind_WcRequestKind_WC_REQ_ENGAGE && m.kind != system_wc_WcRequestKind_WcRequestKind_WC_REQ_DISENGAGE) return;
    WcRequest req{}; req.kind = m.kind;
    std::snprintf(req.source, sizeof req.source, "%.*s", int(sizeof m.source - 1), m.source);
    handle_call(req, s);
}

WcReply WcArbiter::handle_call(const WcRequest& req, WcArbiterState& s) {
    WcReply r{};
    const int k = static_cast<int>(req.kind);
    const ::wc::Req map[] = {::wc::Req::STATUS, ::wc::Req::ENGAGE, ::wc::Req::DISENGAGE,
                             ::wc::Req::ESTOP, ::wc::Req::RELEASE, ::wc::Req::DISARM};
    const std::string why = (k >= 0 && k <= 5) ? s.arb->request(map[k], mono_ms()) : "unknown request";
    r.ok = why.empty();
    put(r.reason, why.empty() ? s.arb->reason().c_str() : why.c_str());
    r.mode = static_cast<decltype(r.mode)>(static_cast<int>(s.arb->mode()));
    if (k != 0) std::fprintf(stderr, "[%s] request %d from '%s' -> %s\n", kNodeName, k, req.source, r.ok ? "ok" : why.c_str());
    return r;
}

}  // namespace ara::wc
