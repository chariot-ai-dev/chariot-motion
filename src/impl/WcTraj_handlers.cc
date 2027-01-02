// WcTraj: canned trajectories anchored at the chair.
#include "lib/WcTraj.hh"

#include <algorithm>
#include <cstring>
#include <string>

#include "ParamsConfig.hh"
#include "chair/numbers.hh"
#include "TimerService.hh"
#include "impl/wc_util.hh"
#include "spr/spr_wire.hh"
#include "ara/rds/stream.h"
#include "ara/rds/transport_if.h"

namespace ara::wc {

namespace {
// the chair's obstacle classes (SprClass): everything that is not ground; a KERB or a STAIRS_OR_DROP stops a chair
// whatever its height band (a 10 cm kerb or a drop), the others when something stands >= the low band
bool chair_obstacle(int cls, int band) {
    switch (cls) {
        case 2: case 3: return true;                                   // KERB, STAIRS_OR_DROP
        case 5: case 6: case 7: case 8: case 9: case 10: case 11: case 12: case 13:
            return (band & (2 | 4)) != 0;                               // WALL .. OTHER_OBSTACLE, low or body band
        default: return false;                                          // UNKNOWN, FLOOR, RAMP
    }
}
// The stream of the perception grid: what `rds {}` in system/wc/package.art would declare (there is why it does not).
// The transport hands a chunk over without its size, so that is fixed here, too.
constexpr uint32_t kSprPool = 262144, kSprHistory = 4;
constexpr const char* kSprStream = "/Spr_meteor/grid";
::ara::rds::Chunk to_rds(const ::ara::spr::frame::ChunkRef& c) {
    ::ara::rds::Chunk r; r.data = c.data; r.size = c.size; r.handle = c.handle; return r;
}
}  // namespace

void WcTraj::init(WcTrajState& s) {
    const auto cfg = ::theia::runtime::get_config().node(kNodeName);
    s.base.profile = cfg.str("profile", "off");
    if (const double v = cfg.f64("v_cruise", 0); v > 0) s.base.v_cruise = std::min(v, ::chair::num::speed_max);
    s.base.radius = cfg.f64("radius", 3.0);
    s.base.s_stop = cfg.f64("length", 10.0);
    s.base.accel = cfg.f64("accel", 0.4);
    s.base.decel = cfg.f64("decel", 0.5);
    s.base.horizon = cfg.f64("horizon", 6.0);
    s.period_s = cfg.f64("period_s", 0.1);
    s.gen = std::make_unique<::wc::TrajGen>(s.base);
    pg_join<EgoState>();
    s.grid_on = cfg.boolean("grid_stop", false);
    s.gp.min_gap = cfg.f64("min_gap", s.gp.min_gap);
    s.gp.range = cfg.f64("grid_range", s.gp.range);
    s.gp.min_cells = int(cfg.u32("grid_min_cells", uint32_t(s.gp.min_cells)));
    s.gp.persist_k = int(cfg.u32("persist_k", uint32_t(s.gp.persist_k))); s.gp.persist_n = int(cfg.u32("persist_n", uint32_t(s.gp.persist_n)));
    s.grid = std::make_unique<::wc::GridMemory>(s.gp);
    if (s.grid_on) {
        std::string why;
        if (!::wc::load_safety_limits(cfg.str("limits_file", ""), &s.box, &why))
            std::fprintf(stderr, "[%s] NO SAFETY LIMITS, the chair will not drive: %s\n", kNodeName, why.c_str());
        ::ara::rds::Runtime::Init("wc_traj");                            // waits for RouDi, and ends the process without it
        s.reader = std::make_unique<::ara::rds::StreamReader>(::ara::rds::resolve_instance(kSprStream, kSprPool, kSprHistory));
        s.pairer = std::make_unique<::ara::spr::frame::Pairer>(
            1, [&s](::ara::spr::frame::Part& p) { s.reader->Release(to_rds(p.c)); }, 1000000000ull, kSprPool);
        if (s.reader->Connect() == ::ara::rds::RdsError::OK)
            s.reader->OnData([this, &s] { if (!s.pending.exchange(true)) ::theia::runtime::post_info(*this, "rds"); });
        pg_join<SprFrameHeader>();
        ::theia::runtime::send_after(::theia::runtime::process_timers(), 50, *this, "pump");
    }
    std::fprintf(stderr, "[%s] up: profile %s (anchors at the first EgoState unless off), grid stop %s\n", kNodeName,
                 s.base.profile.c_str(), s.grid_on ? "ON" : "off");
}

namespace {
// every paired SPR frame: its occupied obstacle cells (base_link) into the grid memory at its capture pose
void pump_spr(WcTrajState& s) {
    s.pairer->pump(::ara::spr::wire::now_ns(), [&s](const auto& h, const auto&, const ::ara::spr::frame::Delivery& d) {
        const ::ara::spr::frame::View& v = d.view;             // of the checked frame
        if (!v.has(2)) return false;
        ::wc::EgoSample pose;
        if (!s.history.at(h.stamp_ns, &pose)) { ++s.spr_no_pose; return false; }
        std::vector<std::pair<float, float>> cells;
        const bool band = v.has(4);
        for (uint32_t iy = 0; iy < v.height; ++iy)
            for (uint32_t ix = 0; ix < v.width; ++ix) {
                const size_t i = size_t(iy) * v.width + ix;
                if (v.at(1, i) == 255) continue;                       // unseen
                if (!chair_obstacle(int(::ara::spr::frame::conservative_class(uint32_t(v.at(2, i)))), band ? v.at(4, i) : (2 | 4))) continue;
                cells.push_back({h.grid.origin_x_m + float(ix) * h.grid.resolution_m, h.grid.origin_y_m + float(iy) * h.grid.resolution_m});
            }
        s.grid->add_frame(cells, pose);
        ++s.spr_frames;
        return true;
    });
}
}  // namespace

void WcTraj::handle_info(const char* info, WcTrajState& s) {
    if (!info || !s.grid_on) return;
    if (std::strcmp(info, "rds") == 0) {
        s.pending = false;
        for (;;) { auto r = s.reader->Take(); if (!r.ok()) break; s.pairer->on_chunk(0, {r.value.data, r.value.size, r.value.handle}); }
    } else if (std::strcmp(info, "pump") == 0) {
        ::theia::runtime::send_after(::theia::runtime::process_timers(), 50, *this, "pump");
    } else return;
    pump_spr(s);
}

void WcTraj::handle_cast(const SprFrameHeader& h, WcTrajState& s) {
    if (!s.grid_on) return;
    s.pairer->on_header(h);
    pump_spr(s);
}

void WcTraj::handle_cast(const EgoState& st, WcTrajState& s) {
    s.ego = {st.x, st.y, st.heading}; s.ego_t = st.sim_ns * 1e-9; s.have_ego = true;
    s.history.add({st.wall_ns, st.x, st.y, st.heading});
    if (!s.gen->active() || (s.grid_on && !s.box.valid())) return;
    if (!s.gen->anchored()) s.gen->anchor(s.ego);
    s.gen->advance(st.x, st.y);
    if (s.ego_t < s.next_plan) return;
    s.next_plan = s.ego_t + s.period_s;
    auto tr = s.gen->plan(s.ego_t, ++s.seq);
    if (s.grid_on) {
        s.last_stop = ::wc::grid_stop(tr, s.grid->cells(), s.box, s.gp);   // the planner's grid_limit, the safety box
        if (s.last_stop.stop) ++s.stops;
    }
    Trajectory t{};
    t.stamp_ns = st.sim_ns; t.sequence = tr.sequence; t.run = st.run; t.tick = st.tick;
    t.points_count = static_cast<pb_size_t>(std::min<size_t>(tr.points.size(), 80));
    for (pb_size_t i = 0; i < t.points_count; ++i) {
        const auto& p = tr.points[i];
        t.points[i] = {p.x, p.y, p.heading, p.curvature, p.velocity, p.acceleration, p.t};
    }
    broadcast_traj_out_traj(t);
}

WcTrajStatus WcTraj::handle_call(const WcTrajCmd& cmd, WcTrajState& s) {
    WcTrajStatus r{};
    ::wc::TrajGenParams p = s.base;
    p.profile = cmd.profile[0] ? cmd.profile : "off";
    if (cmd.v_cruise > 0) p.v_cruise = cmd.v_cruise;
    if (cmd.radius != 0) p.radius = cmd.radius;
    if (cmd.length > 0) p.s_stop = cmd.length;
    const bool known = p.profile == "off" || p.profile == "straight" || p.profile == "circle" ||
                       p.profile == "eight" || p.profile == "stop";
    if (known) {
        s.gen = std::make_unique<::wc::TrajGen>(p);
        s.next_plan = 0;
        if (s.have_ego && s.gen->active()) s.gen->anchor(s.ego);
        std::fprintf(stderr, "[%s] start %s v %.2f r %.2f length %.1f\n", kNodeName, p.profile.c_str(),
                     p.v_cruise, p.radius, p.s_stop);
    }
    r.ok = known && (p.profile == "off" || (s.have_ego && (!s.grid_on || s.box.valid())));
    put(r.profile, s.gen->params().profile.c_str());
    r.anchored = s.gen->anchored(); r.s = float(s.gen->s_ego()); r.length = float(s.gen->params().s_stop);
    r.done = s.gen->done();
    r.grid_on = s.grid_on; r.spr_frames = s.spr_frames; r.spr_no_pose = s.spr_no_pose;
    r.cells = uint32_t(s.grid ? s.grid->cells().size() : 0); r.stopping = s.last_stop.stop;
    r.s_obstacle = float(s.last_stop.s_obstacle); r.s_stop = float(s.last_stop.s_stop); r.stops = s.stops;
    return r;
}

WcTrajStatus WcTraj::handle_call(const WcEmpty&, WcTrajState& s) {
    WcTrajCmd keep{};                                  // a status: the Start path without restarting
    WcTrajStatus r{};
    std::snprintf(r.profile, sizeof r.profile, "%s", s.gen->params().profile.c_str());
    r.ok = true; r.anchored = s.gen->anchored(); r.s = float(s.gen->s_ego()); r.length = float(s.gen->params().s_stop);
    r.done = s.gen->done();
    r.grid_on = s.grid_on; r.spr_frames = s.spr_frames; r.spr_no_pose = s.spr_no_pose;
    r.cells = uint32_t(s.grid ? s.grid->cells().size() : 0); r.stopping = s.last_stop.stop;
    r.s_obstacle = float(s.last_stop.s_obstacle); r.s_stop = float(s.last_stop.s_stop); r.stops = s.stops;
    (void)keep;
    return r;
}

}  // namespace ara::wc
