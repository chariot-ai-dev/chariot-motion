// LaneMap + the reference (trajplan.hh).
#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#include "trajplan/lanemap.hh"

namespace trajplan {

double wrap_pi(double a) {
    while (a > M_PI) a -= 2 * M_PI;
    while (a < -M_PI) a += 2 * M_PI;
    return a;
}

Pose carla_to_enu_rear(double x, double y, double yaw_deg, double rear_offset) {
    Pose p;
    p.heading = wrap_pi(-yaw_deg * M_PI / 180.0);
    p.x = x + rear_offset * std::cos(p.heading);
    p.y = -y + rear_offset * std::sin(p.heading);
    return p;
}

bool LaneMap::load(const std::string& path, std::string* err) {
    std::ifstream f(path);
    if (!f) {
        if (err) *err = "cannot open " + path;
        return false;
    }
    lanes_.clear();
    std::string line, tag;
    Lane* cur = nullptr;
    while (std::getline(f, line)) {
        std::istringstream is(line);
        is >> tag;
        if (tag == "p" && cur) {
            double x, y, w = -1;
            is >> x >> y;
            if (!(is >> w)) w = -1;
            if (!cur->x.empty()) {
                const double d = std::hypot(x - cur->x.back(), y - cur->y.back());
                if (d < 1e-6) continue;
                cur->s.push_back(cur->s.back() + d);
            } else {
                cur->s.push_back(0);
            }
            cur->x.push_back(x);
            cur->y.push_back(y);
            if (w >= 0) cur->width.push_back(w);
        } else if (tag == "lane") {
            Lane l;
            int junc = 0, n = 0;
            is >> l.id >> l.road >> l.section >> l.lane_id >> junc >> l.speed >> n;
            if (!(is >> l.left >> l.right >> l.opposite)) l.left = l.right = l.opposite = -1;
            l.junction = junc != 0;
            if (l.id != static_cast<int>(lanes_.size())) {
                if (err) *err = "lane ids not dense at " + std::to_string(l.id);
                return false;
            }
            lanes_.push_back(std::move(l));
            cur = &lanes_.back();
        } else if (tag == "succ") {
            int id, s;
            is >> id;
            if (id < 0 || id >= static_cast<int>(lanes_.size())) continue;
            while (is >> s) lanes_[static_cast<size_t>(id)].succ.push_back(s);
        } else if (tag == "lanemap") {
            is >> version_ >> name_;
        }
    }
    for (auto& l : lanes_)
        if (!l.width.empty() && l.width.size() != l.x.size()) l.width.clear();
    for (const auto& l : lanes_)
        if (l.x.size() < 2) {
            if (err) *err = "lane " + std::to_string(l.id) + " has < 2 points";
            return false;
        }
    if (lanes_.empty() && err) *err = "no lanes in " + path;
    // the grid: each lane in every cell its polyline passes (segments sampled every 2 m)
    grid_.clear();
    for (const auto& l : lanes_) {
        int64_t last = INT64_MIN;
        for (size_t i = 0; i + 1 < l.x.size(); ++i) {
            const double dx = l.x[i + 1] - l.x[i], dy = l.y[i + 1] - l.y[i];
            const int nseg = std::max(1, static_cast<int>(std::hypot(dx, dy) / 2.0));
            for (int k = 0; k <= nseg; ++k) {
                const double u = static_cast<double>(k) / nseg;
                const int64_t key = cell_key(static_cast<int64_t>(std::floor((l.x[i] + u * dx) / kCell)),
                                             static_cast<int64_t>(std::floor((l.y[i] + u * dy) / kCell)));
                if (key == last) continue;
                last = key;
                auto& v = grid_[key];
                if (v.empty() || v.back() != l.id) v.push_back(l.id);
            }
        }
    }
    return !lanes_.empty();
}

std::vector<int> LaneMap::lanes_near(double x, double y) const {
    std::vector<int> out;
    const int64_t cx = static_cast<int64_t>(std::floor(x / kCell)), cy = static_cast<int64_t>(std::floor(y / kCell));
    for (int64_t i = -1; i <= 1; ++i)
        for (int64_t j = -1; j <= 1; ++j) {
            const auto it = grid_.find(cell_key(cx + i, cy + j));
            if (it == grid_.end()) continue;
            out.insert(out.end(), it->second.begin(), it->second.end());
        }
    std::sort(out.begin(), out.end());
    out.erase(std::unique(out.begin(), out.end()), out.end());
    return out;
}

double LaneMap::heading_at(int li, double s) const {
    const Lane& l = lane(li);
    const size_t n = l.s.size();
    size_t i = static_cast<size_t>(std::upper_bound(l.s.begin(), l.s.end(), s) - l.s.begin());
    i = std::min(std::max<size_t>(i, 1), n - 1);
    return std::atan2(l.y[i] - l.y[i - 1], l.x[i] - l.x[i - 1]);
}

LanePos LaneMap::localize(const Pose& p, int hint) const {
    std::vector<int> chain;
    if (hint >= 0) {
        chain.push_back(hint);
        for (int s : lane(hint).succ) chain.push_back(s);
    }
    return localize(p, chain);
}

LanePos LaneMap::localize(const Pose& p, const std::vector<int>& chain) const {
    struct Cand { int lane; double s, lat, herr, d; bool inside; };
    Cand best{-1, 0, 0, 0, std::numeric_limits<double>::max(), false};
    std::vector<Cand> on_chain(chain.size(), best);
    const std::vector<int> near = lanes_near(p.x, p.y);   // the grid: within ~10 m (off-map is > 6 m)
    for (int lid : near) {
        const auto& l = lanes_[static_cast<size_t>(lid)];
        Cand lb = best;                       // this lane's nearest point
        lb.d = std::numeric_limits<double>::max();
        for (size_t i = 0; i + 1 < l.x.size(); ++i) {
            const double dx = l.x[i + 1] - l.x[i], dy = l.y[i + 1] - l.y[i];
            const double len2 = dx * dx + dy * dy;
            double u = ((p.x - l.x[i]) * dx + (p.y - l.y[i]) * dy) / len2;
            // distance to the segment; `inside` = the ego is alongside the
            // lane (not past its first or last point)
            const bool inside = !(i == 0 && u < 0) && !(i + 2 == l.x.size() && u > 1);
            u = std::clamp(u, 0.0, 1.0);
            const double px = l.x[i] + u * dx, py = l.y[i] + u * dy;
            const double d = std::hypot(p.x - px, p.y - py);
            const double h = std::atan2(dy, dx);
            const double herr = wrap_pi(p.heading - h);
            if (std::fabs(herr) > M_PI / 3) continue;
            const double len = std::sqrt(len2);
            const double lat = (-(p.x - l.x[i]) * dy + (p.y - l.y[i]) * dx) / len;
            if (d < lb.d) lb = Cand{l.id, l.s[i] + u * len, lat, herr, d, inside};
        }
        if (lb.lane < 0) continue;
        if (lb.d < best.d) best = lb;
        for (size_t j = 0; j < chain.size(); ++j)
            if (chain[j] == l.id && lb.inside) on_chain[j] = lb;
    }
    LanePos r;
    Cand c = best;
    for (const auto& oc : on_chain)          // the first chain lane close enough
        if (oc.lane >= 0 && oc.d < best.d + 1.0) {
            c = oc;
            break;
        }
    if (c.lane < 0 || c.d > 6.0) return r;   // off the map
    r.lane = c.lane;
    r.s = c.s;
    r.lateral = c.lat;
    r.heading_err = c.herr;
    return r;
}

LanePos LaneMap::project(const Pose& p, int li) const {
    LanePos r;
    if (li < 0 || li >= static_cast<int>(lanes_.size())) return r;
    const Lane& l = lane(li);
    double bd = std::numeric_limits<double>::max();
    for (size_t i = 0; i + 1 < l.x.size(); ++i) {
        const double dx = l.x[i + 1] - l.x[i], dy = l.y[i + 1] - l.y[i];
        const double len2 = dx * dx + dy * dy, len = std::sqrt(len2);
        const double u = std::clamp(((p.x - l.x[i]) * dx + (p.y - l.y[i]) * dy) / len2, 0.0, 1.0);
        const double d = std::hypot(p.x - (l.x[i] + u * dx), p.y - (l.y[i] + u * dy));
        if (d < bd) {
            bd = d;
            r.lane = li;
            r.s = l.s[i] + u * len;
            r.lateral = (-(p.x - l.x[i]) * dy + (p.y - l.y[i]) * dx) / len;
            r.heading_err = wrap_pi(p.heading - std::atan2(dy, dx));
        }
    }
    return r;
}

int LaneMap::choose_successor(int li, const std::string& policy) const {
    const Lane& l = lane(li);
    if (l.succ.empty()) return -1;
    if (l.succ.size() == 1) return l.succ[0];
    const double h0 = heading_at(li, l.length());
    int best = l.succ[0];
    double best_v = std::numeric_limits<double>::max();
    for (int s : l.succ) {
        const Lane& n = lane(s);
        const double h1 = heading_at(s, std::min(15.0, n.length()));
        const double turn = wrap_pi(h1 - h0);     // + left
        double v = std::fabs(turn);
        if (policy == "left") v = -turn;
        else if (policy == "right") v = turn;
        if (v < best_v) {
            best_v = v;
            best = s;
        }
    }
    return best;
}

}  // namespace trajplan
