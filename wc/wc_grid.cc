#include "wc/wc_grid.hh"

#include <algorithm>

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

GridStop grid_stop(nina_control::Trajectory& tr, const std::vector<trajplan::GridCell>& cells, const GridParams& p) {
    GridStop g; g.cells = int(cells.size());
    if (tr.points.size() < 2 || cells.empty()) return g;
    // the trajectory as the planner's reference: positions along the path, ~0.05 m apart
    trajplan::Reference ref;
    double s = 0;
    std::vector<double> s_of(tr.points.size(), 0);
    for (size_t i = 0; i < tr.points.size(); ++i) {
        if (i) s += std::hypot(tr.points[i].x - tr.points[i - 1].x, tr.points[i].y - tr.points[i - 1].y);
        s_of[i] = s;
    }
    const double len = s;
    for (double q = 0; q <= len + 1e-9; q += 0.05) {
        const auto pt = nina_control::at_arc(tr, q);
        ref.pts.push_back({pt.x, pt.y, pt.heading, pt.curvature, q, 10.0, 0});
    }
    if (ref.pts.size() < 2) return g;
    trajplan::ObstacleParams op;
    op.ego_front = p.ego_front; op.ego_half_width = p.ego_half_width; op.lat_margin = p.lat_margin;
    op.min_gap = p.min_gap; op.grid_range = p.range; op.grid_min_cells = p.min_cells;
    trajplan::PathObstacle ob{};
    if (!trajplan::grid_limit(ref, cells, op, &ob)) {
        // The NEAR-ZONE GUARD: obstacle cells between the chair's front and min_gap + 0.3 m beyond it (within the
        // half width + margin) = stand now. grid_limit (566e656) reports hits within ego_front / 2 as clear, which
        // lifted the stop exactly at the stop point (SITL: the chair drove into the box); kept after the upstream
        // fix as defence in depth. Not a second planner: one box in front of the chair, at its current pose.
        const auto& p0 = tr.points.front();
        const double c = std::cos(p0.heading), sn = std::sin(p0.heading), reach = p.ego_front + p.min_gap + 0.3;
        int n = 0;
        for (const auto& cell : cells) {
            const double dx = cell.x - p0.x, dy = cell.y - p0.y;
            const double lx = dx * c + dy * sn, ly = -dx * sn + dy * c;
            if (lx > p.ego_front && lx <= reach && std::fabs(ly) <= p.ego_half_width + p.lat_margin) ++n;
        }
        if (n < p.min_cells) return g;
        g.stop = true; g.near_guard = true; g.s_obstacle = 0; g.s_stop = 0;
        for (auto& pt : tr.points) { pt.velocity = 0; pt.acceleration = 0; }
        return g;
    }
    g.stop = true;
    // grid_limit (566e656) reports s_rear = s_hit + ego_front - 1.0, where s_hit is the path position of base_link
    // at which the swept footprint first holds the cells (the front touches them) and 1.0 m is its hard-coded car
    // rear overhang (asked to become ObstacleParams::ego_rear). The chair stops its base_link min_gap before s_hit.
    constexpr double kUpstreamRearOverhang = 1.0;
    const double s_hit = ob.s_rear - p.ego_front + kUpstreamRearOverhang;
    g.s_obstacle = s_hit + p.ego_front;                     // the obstacle's near edge from base_link
    g.s_stop = std::max(0.0, s_hit - p.min_gap);
    for (size_t i = 0; i < tr.points.size(); ++i) {
        const double room = g.s_stop - s_of[i];
        const double vcap = room <= 0 ? 0.0 : std::sqrt(2 * p.decel * room);
        if (tr.points[i].velocity > vcap) tr.points[i].velocity = vcap;
        if (room <= 0) tr.points[i].acceleration = 0;
    }
    return g;
}

}  // namespace wc
