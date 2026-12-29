#include "wc/wc_grid.hh"

#include <algorithm>

#include "wc/wc_core.hh"

namespace wc {

namespace {
constexpr double kBin = 0.10;
int64_t key(double x, double y) {
    const int64_t ix = int64_t(std::floor(x / kBin)), iy = int64_t(std::floor(y / kBin));
    return (ix << 32) ^ (iy & 0xffffffff);
}
}  // namespace

bool EgoHistory::at(uint64_t t, EgoSample* out) const {
    if (h_.empty()) return false;
    if (t <= h_.front().wall_ns) { if (h_.front().wall_ns - t > 200000000ull) return false; *out = h_.front(); return true; }
    if (t >= h_.back().wall_ns) { if (t - h_.back().wall_ns > 200000000ull) return false; *out = h_.back(); return true; }
    for (size_t i = 1; i < h_.size(); ++i)
        if (h_[i].wall_ns >= t) {
            const auto& a = h_[i - 1]; const auto& b = h_[i];
            const double f = b.wall_ns > a.wall_ns ? double(t - a.wall_ns) / double(b.wall_ns - a.wall_ns) : 0;
            out->wall_ns = t; out->x = a.x + f * (b.x - a.x); out->y = a.y + f * (b.y - a.y);
            out->heading = a.heading + f * nina_control::wrap_pi(b.heading - a.heading);
            return true;
        }
    return false;
}

void GridMemory::add_frame(const std::vector<std::pair<float, float>>& base_cells, const EgoSample& e) {
    const double c = std::cos(e.heading), s = std::sin(e.heading);
    std::vector<int64_t> keys; keys.reserve(base_cells.size());
    for (const auto& [bx, by] : base_cells) {
        if (bx * bx + by * by > p_.range * p_.range) continue;
        keys.push_back(key(e.x + bx * c - by * s, e.y + bx * s + by * c));
    }
    std::sort(keys.begin(), keys.end()); keys.erase(std::unique(keys.begin(), keys.end()), keys.end());
    frames_.push_back(std::move(keys));
    while (int(frames_.size()) > p_.persist_n) frames_.pop_front();
}

std::vector<trajplan::GridCell> GridMemory::cells() const {
    std::map<int64_t, int> count;
    for (const auto& f : frames_) for (int64_t k : f) ++count[k];
    std::vector<trajplan::GridCell> out;
    const int need = std::min<int>(p_.persist_k, int(frames_.size()));
    for (const auto& [k, n] : count) {
        if (n < need) continue;
        const int64_t ix = k >> 32; const int32_t iy = int32_t(k & 0xffffffff);
        out.push_back({(double(ix) + 0.5) * kBin, (double(iy) + 0.5) * kBin});
    }
    return out;
}

double StopModel::speed_for(double room, double gap) const {
    if (!(room > 0)) return 0;
    // v * delay + v^2 / (2 a) = d
    const auto v_of = [this](double d, double a) { return a * (std::sqrt(delay_s * delay_s + 2 * d / a) - delay_s); };
    return std::min(v_of(room, decel), v_of(room + std::max(0.0, gap), 0.5 * decel));
}

GridStop grid_stop(const nina_control::Trajectory& tr, const nina_control::Pose& pose, double v,
                   const std::vector<trajplan::GridCell>& cells, const SafetyLimits& box, const GridParams& p,
                   const StopModel& m) {
    GridStop g; g.cells = int(cells.size());
    if (tr.points.empty() || cells.empty()) return g;
    constexpr double kStep = 0.05;
    double len = 0;
    for (size_t i = 1; i < tr.points.size(); ++i)
        len += std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
    const double begin = tr.points.size() > 1 ? nina_control::project(tr, pose).s : 0;
    const double run = std::max(len - begin, m.distance(v));

    // the motion as the planner's reference, kStep apart
    const ChairPursuitParams pp;
    trajplan::Reference ref;
    nina_control::Pose q = pose; double k = 0;
    for (double s = 0; s <= run + 1e-9; s += kStep) {
        ref.pts.push_back({q.x, q.y, q.heading, k, s, 10.0, 0});
        const double at = tr.points.size() > 1 ? nina_control::project(tr, q).s : 0;
        const auto goal = nina_control::at_arc(tr, at + std::max(pp.lookahead_min, pp.lookahead_time * std::fabs(v)));
        const double ld = std::hypot(goal.x - q.x, goal.y - q.y);
        if (ld >= pp.min_goal) {
            k = 2 * std::sin(nina_control::wrap_pi(std::atan2(goal.y - q.y, goal.x - q.x) - q.heading)) / ld;
            const double km = std::tan(pp.max_steer) / pp.wheelbase;
            k = std::max(-km, std::min(km, k));
        }
        const double h = q.heading + 0.5 * k * kStep;
        q.x += kStep * std::cos(h); q.y += kStep * std::sin(h); q.heading = nina_control::wrap_pi(q.heading + k * kStep);
    }
    trajplan::ObstacleParams op;                            // its defaults are a car's: every size is set here
    op.ego_front = box.front; op.ego_rear = box.rear; op.ego_half_width = box.side; op.lat_margin = 0;
    op.body_front = box.body_front; op.body_rear = box.body_rear; op.body_half_width = box.body_side;
    op.grid_cell_half = 0.5 * kBin;
    op.min_gap = p.min_gap; op.grid_range = p.range; op.grid_min_cells = p.min_cells;
    trajplan::PathObstacle ob{};
    if (!trajplan::grid_limit(ref, cells, op, &ob)) return g;
    // s_rear is the obstacle's near face from base_link along the path. Planner 566e656 reported it 1.0 m short (a car's
    // rear overhang); 08b041f does not, so nothing is corrected here.
    g.stop = true;
    g.s_obstacle = ob.s_rear;
    g.s_stop = std::max(0.0, ob.s_rear - box.front - p.min_gap);
    return g;
}

void cap_to_stop(nina_control::Trajectory& tr, double room, double v, const GridParams& p, const StopModel& m) {
    const bool now = room <= 0 || std::fabs(v) > m.speed_for(room, p.min_gap) + 0.15;
    double s = 0;
    for (size_t i = 0; i < tr.points.size(); ++i) {
        if (i) s += std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
        const double vcap = now ? 0.0 : m.speed_for(room - s, p.min_gap);
        if (tr.points[i].velocity > vcap) { tr.points[i].velocity = vcap; tr.points[i].acceleration = 0; }
    }
}

}  // namespace wc
