// The reference: the lane ahead (trajplan.hh).
#include <algorithm>
#include <cmath>

#include "trajplan/trajplan.hh"

namespace trajplan {

RefPoint Reference::at(double s) const {
    if (pts.empty()) return RefPoint{};
    if (s <= pts.front().s) return pts.front();
    if (s >= pts.back().s) return pts.back();
    size_t i = static_cast<size_t>(
        std::upper_bound(pts.begin(), pts.end(), s,
                         [](double v, const RefPoint& p) { return v < p.s; }) - pts.begin());
    const RefPoint& a = pts[i - 1];
    const RefPoint& b = pts[i];
    const double u = (s - a.s) / std::max(1e-9, b.s - a.s);
    RefPoint r = a;
    r.x = a.x + u * (b.x - a.x);
    r.y = a.y + u * (b.y - a.y);
    r.heading = a.heading + u * wrap_pi(b.heading - a.heading);
    r.curvature = a.curvature + u * (b.curvature - a.curvature);
    r.v_limit = std::min(a.v_limit, b.v_limit);
    r.s = s;
    return r;
}

// Point on a lane polyline at s.
static void lane_point(const Lane& l, double s, double& x, double& y) {
    const size_t n = l.s.size();
    size_t i = static_cast<size_t>(std::upper_bound(l.s.begin(), l.s.end(), s) - l.s.begin());
    i = std::min(std::max<size_t>(i, 1), n - 1);
    const double u = (s - l.s[i - 1]) / std::max(1e-9, l.s[i] - l.s[i - 1]);
    x = l.x[i - 1] + u * (l.x[i] - l.x[i - 1]);
    y = l.y[i - 1] + u * (l.y[i] - l.y[i - 1]);
}

Reference build_reference(const LaneMap& m, const LanePos& lp, double length,
                          const ProfileParams& pp, const std::vector<int>& chain) {
    Reference ref;
    if (!lp.ok()) return ref;
    ref.lateral0 = lp.lateral;
    ref.heading0 = lp.heading_err;
    int li = lp.lane;
    double s_lane = std::max(0.0, lp.s);
    auto next_of = [&](int cur) {
        for (size_t j = 0; j + 1 < chain.size(); ++j)
            if (chain[j] == cur)
                for (int s : m.lane(cur).succ)
                    if (s == chain[j + 1]) return s;
        return m.choose_successor(cur, pp.junction);
    };
    double s = 0;
    ref.lanes.push_back(li);
    std::vector<double> xs, ys, vl;
    std::vector<int> ln;
    while (s <= length + 1e-9) {
        const Lane* L = &m.lane(li);
        while (s_lane > L->length()) {
            const int nx = next_of(li);
            if (nx < 0) break;
            s_lane -= L->length();
            li = nx;
            L = &m.lane(li);
            ref.lanes.push_back(li);
        }
        if (s_lane > L->length()) break;          // dead end
        double x, y;
        lane_point(*L, s_lane, x, y);
        xs.push_back(x);
        ys.push_back(y);
        double v = L->speed;
        if (pp.v_max > 0) v = std::min(v, pp.v_max);
        vl.push_back(v);
        ln.push_back(li);
        s += pp.ds;
        s_lane += pp.ds;
    }
    finish_reference(ref, xs, ys, vl, ln, pp);
    return ref;
}

// The polyline -> the reference's points: heading over a 2 m window (seams
// smoothed), curvature from it, the curve's speed limit.
void finish_reference(Reference& ref, const std::vector<double>& xs, const std::vector<double>& ys,
                      const std::vector<double>& vl, const std::vector<int>& ln, const ProfileParams& pp) {
    const size_t n = xs.size();
    if (n < 3) return;
    // heading over a 2 m window (seams between lanes are smoothed out)
    const int w = std::max(1, static_cast<int>(std::lround(1.0 / pp.ds)));
    std::vector<double> h(n), k(n);
    for (size_t i = 0; i < n; ++i) {
        const size_t a = i >= static_cast<size_t>(w) ? i - w : 0;
        const size_t b = std::min(n - 1, i + w);
        h[i] = std::atan2(ys[b] - ys[a], xs[b] - xs[a]);
    }
    for (size_t i = 0; i < n; ++i) {
        const size_t a = i >= static_cast<size_t>(w) ? i - w : 0;
        const size_t b = std::min(n - 1, i + w);
        k[i] = wrap_pi(h[b] - h[a]) / std::max(pp.ds, (b - a) * pp.ds);
    }
    ref.pts.reserve(n);
    for (size_t i = 0; i < n; ++i) {
        double v = vl[i];
        if (std::fabs(k[i]) > 1e-4) v = std::min(v, std::sqrt(pp.lat_accel / std::fabs(k[i])));
        ref.pts.push_back({xs[i], ys[i], h[i], k[i], i * pp.ds, v, ln[i]});
    }
}

Reference build_reference_reverse(const LaneMap& m, const Pose& start, int lane, double length,
                                  const ProfileParams& pp) {
    Reference ref;
    if (lane < 0) return ref;
    // the start BEYOND this lane's s = 0 (it ends behind the ego against its
    // direction): its predecessor is the opposite lane where the ego is
    auto pred_of = [&](int li) {
        int best = -1;
        double bt = 1e9;
        const double h0 = m.heading_at(li, 0.0);
        for (const auto& L : m.lanes())
            for (int sx : L.succ)
                if (sx == li) {
                    const double t = std::fabs(wrap_pi(m.heading_at(L.id, L.length()) - h0));
                    if (t < bt) { bt = t; best = L.id; }
                }
        return best;
    };
    LanePos q = m.project(start, lane);
    for (int k = 0; k < 4 && q.ok() && q.s <= 0.05; ++k) {
        const int p = pred_of(lane);
        if (p < 0) break;
        lane = p;
        q = m.project(start, lane);
    }
    if (!q.ok()) return ref;
    // the start relative to the REVERSED lane: left / right swap, heading + pi
    ref.lateral0 = -q.lateral;
    ref.heading0 = wrap_pi(start.heading - (m.heading_at(lane, q.s) + M_PI));
    int li = lane;
    double s_lane = std::clamp(q.s, 0.0, m.lane(li).length());
    ref.lanes.push_back(li);
    std::vector<double> xs, ys, vl;
    std::vector<int> ln;
    for (double s = 0; s <= length + 1e-9; s += pp.ds, s_lane -= pp.ds) {
        while (s_lane < 0) {                       // into a predecessor (the straightest one)
            const int best = pred_of(li);
            if (best < 0 || m.lane(best).junction) break;   // never into a junction against its way
            li = best;
            s_lane += m.lane(li).length();
            ref.lanes.push_back(li);
        }
        if (s_lane < 0) break;                     // the road's start
        const Lane& L = m.lane(li);
        double x, y;
        lane_point(L, s_lane, x, y);
        xs.push_back(x);
        ys.push_back(y);
        vl.push_back(pp.v_max > 0 ? std::min(L.speed, pp.v_max) : L.speed);
        ln.push_back(li);
    }
    finish_reference(ref, xs, ys, vl, ln, pp);
    return ref;
}

}  // namespace trajplan
