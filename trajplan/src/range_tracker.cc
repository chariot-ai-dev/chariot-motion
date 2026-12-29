// range_tracker.cc: see include/trajplan/range_tracker.hh (the range channel).
#include "trajplan/range_tracker.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace trajplan {

namespace {
double wrap(double a) { return std::atan2(std::sin(a), std::cos(a)); }
uint32_t seed_key(RangeSource s, const RangeObs& o) {
    const uint32_t id = s == RangeSource::STEREO ? o.track_hint : o.object_id;
    return id ? (static_cast<uint32_t>(s) << 24) | (id & 0xffffff) : 0;
}
// to the map: (x, y) of base_link at the ego pose
void to_map(double ex, double ey, double eh, double bx, double by, double& mx, double& my) {
    mx = ex + bx * std::cos(eh) - by * std::sin(eh);
    my = ey + bx * std::sin(eh) + by * std::cos(eh);
}
void to_base(double ex, double ey, double eh, double mx, double my, double& bx, double& by) {
    const double dx = mx - ex, dy = my - ey;
    bx = dx * std::cos(eh) + dy * std::sin(eh);
    by = -dx * std::sin(eh) + dy * std::cos(eh);
}
}  // namespace

ClassGroup group_of_spr_class(uint32_t cls) {
    switch (cls) {
        case 9: return ClassGroup::PERSON;
        case 10: return ClassGroup::VEHICLE;
        case 11: return ClassGroup::MOBILITY;
        case 0: return ClassGroup::UNKNOWN;
        default: return ClassGroup::STATIC;
    }
}
bool groups_compatible(ClassGroup a, ClassGroup b) {
    if (a == ClassGroup::UNKNOWN || b == ClassGroup::UNKNOWN || a == b) return true;
    // a person on a mobility device / a mobility device read as a person: compatible; a vehicle is neither
    return (a == ClassGroup::PERSON && b == ClassGroup::MOBILITY) || (a == ClassGroup::MOBILITY && b == ClassGroup::PERSON);
}

bool adds_obstacle(const RangeTrack& tr, double dist_m, double near_m, double moving_v,
                   const std::function<double(double, double)>& cell_dist, double grid_agree_m) {
    if (tr.pe < 0.2) return false;
    if (!tr.confirmed) return dist_m <= near_m;
    if (!tr.moving(moving_v)) {   // static: only with a stereo fix, and only where the grid has nothing there
        if (tr.last_stereo < -1e8) return false;
        return !cell_dist || cell_dist(tr.x[0], tr.x[1]) > grid_agree_m + 2.0 * tr.sigma();
    }
    return true;
}

double RangeTrack::sigma() const {
    const double a = P[0], b = P[1], d = P[5];
    const double tr = a + d, det = a * d - b * b;
    const double l = tr / 2 + std::sqrt(std::max(0.0, tr * tr / 4 - det));
    return std::sqrt(std::max(0.0, l));
}
bool RangeTrack::moving(double v_thr) const { return std::hypot(x[2], x[3]) > v_thr; }

double RangeTracker::q_of(ClassGroup g) const {
    switch (g) {
        case ClassGroup::PERSON: return p_.q_person;
        case ClassGroup::MOBILITY: return p_.q_mobility;
        case ClassGroup::VEHICLE: return p_.q_vehicle;
        case ClassGroup::STATIC: return p_.q_static;
        default: return p_.q_unknown;
    }
}

double RangeTracker::group_scale(ClassGroup g) const {
    auto it = gscale_.find(g);
    return it == gscale_.end() ? 1.0 : it->second;
}

void RangeTracker::predict(RangeTrack& tr, double t) const {
    const double dt = t - tr.t;
    if (dt <= 0) return;
    auto& x = tr.x; auto& P = tr.P;
    x[0] += x[2] * dt; x[1] += x[3] * dt;
    // P = F P F' + Q (F: position += velocity dt), per axis pair (0, 2) and (1, 3)
    double Pn[16];
    for (int i = 0; i < 16; ++i) Pn[i] = P[i];
    auto at = [&](int r, int c) -> double& { return Pn[r * 4 + c]; };
    // F P
    for (int c = 0; c < 4; ++c) { at(0, c) += dt * P[2 * 4 + c]; at(1, c) += dt * P[3 * 4 + c]; }
    double FP[16];
    for (int i = 0; i < 16; ++i) FP[i] = Pn[i];
    // (F P) F'
    for (int r = 0; r < 4; ++r) { Pn[r * 4 + 0] = FP[r * 4 + 0] + dt * FP[r * 4 + 2]; Pn[r * 4 + 1] = FP[r * 4 + 1] + dt * FP[r * 4 + 3]; }
    const double q = q_of(tr.group), q2 = q * q;
    const double a = q2 * dt * dt * dt * dt / 4, b = q2 * dt * dt * dt / 2, c = q2 * dt * dt;
    at(0, 0) += a; at(1, 1) += a; at(0, 2) += b; at(2, 0) += b; at(1, 3) += b; at(3, 1) += b; at(2, 2) += c; at(3, 3) += c;
    for (int i = 0; i < 16; ++i) P[i] = Pn[i];
    tr.t = t;
}

// the polar measurement (r, b) about (ox, oy): d2 = the Mahalanobis distance; apply = also update the track
bool RangeTracker::polar_update(RangeTrack& tr, double ox, double oy, double r, double b, double vr, double vb,
                                double* d2_out, bool apply) const {
    const double dx = tr.x[0] - ox, dy = tr.x[1] - oy;
    const double rh = std::max(1e-3, std::hypot(dx, dy)), bh = std::atan2(dy, dx);
    const double H[2][4] = {{dx / rh, dy / rh, 0, 0}, {-dy / (rh * rh), dx / (rh * rh), 0, 0}};
    const auto& P = tr.P;
    double PH[4][2];   // P H'
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 2; ++j) { double s = 0; for (int k = 0; k < 4; ++k) s += P[i * 4 + k] * H[j][k]; PH[i][j] = s; }
    double S[2][2];
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j) { double s = 0; for (int k = 0; k < 4; ++k) s += H[i][k] * PH[k][j]; S[i][j] = s; }
    S[0][0] += std::max(vr, p_.var_range_floor); S[1][1] += std::max(vb, p_.var_bearing_floor);
    const double det = S[0][0] * S[1][1] - S[0][1] * S[1][0];
    if (!(det > 0)) return false;
    const double Si[2][2] = {{S[1][1] / det, -S[0][1] / det}, {-S[1][0] / det, S[0][0] / det}};
    const double y[2] = {r - rh, wrap(b - bh)};
    const double d2 = y[0] * (Si[0][0] * y[0] + Si[0][1] * y[1]) + y[1] * (Si[1][0] * y[0] + Si[1][1] * y[1]);
    if (d2_out) *d2_out = d2;
    if (!apply) return true;
    double K[4][2];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 2; ++j) K[i][j] = PH[i][0] * Si[0][j] + PH[i][1] * Si[1][j];
    for (int i = 0; i < 4; ++i) tr.x[i] += K[i][0] * y[0] + K[i][1] * y[1];
    // P = (I - K H) P (I - K H)' + K R K' (Joseph: stays symmetric, positive)
    double IKH[4][4];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) IKH[i][j] = (i == j ? 1.0 : 0.0) - (K[i][0] * H[0][j] + K[i][1] * H[1][j]);
    double A[4][4];
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) { double s = 0; for (int k = 0; k < 4; ++k) s += IKH[i][k] * P[k * 4 + j]; A[i][j] = s; }
    const double R0 = std::max(vr, p_.var_range_floor), R1 = std::max(vb, p_.var_bearing_floor);
    for (int i = 0; i < 4; ++i)
        for (int j = 0; j < 4; ++j) {
            double s = 0; for (int k = 0; k < 4; ++k) s += A[i][k] * IKH[j][k];
            tr.P[i * 4 + j] = s + K[i][0] * R0 * K[j][0] + K[i][1] * R1 * K[j][1];
        }
    return true;
}

bool RangeTracker::could_see(RangeSource s, const RangeTrack& tr, const RangeSetIn& set) const {
    double bx, by;
    to_base(set.ex, set.ey, set.eh, tr.x[0], tr.x[1], bx, by);
    if (s == RangeSource::STEREO) {
        const double z = bx - p_.stereo_cx, l = by - p_.stereo_cy;
        if (z < p_.stereo_z_min || z > p_.stereo_z_max) return false;
        return std::fabs(std::atan2(l, z)) < p_.stereo_half_fov - 0.087;   // 5 deg in from the edge: EDGE is no miss
    }
    const double d = std::hypot(bx, by);
    if (s == RangeSource::MONO) {
        if (d > p_.mono_range) return false;
        return !(bx > p_.shadow_x0 && bx < p_.shadow_x1 && std::fabs(by) < p_.shadow_hy);   // the legs' shadow
    }
    if (s == RangeSource::GT)
        return d <= p_.gt_range && bx > 0 && std::fabs(std::atan2(by, bx)) < p_.gt_half_fov &&
               !(bx > p_.shadow_x0 && bx < p_.shadow_x1 && std::fabs(by) < p_.shadow_hy);
    return false;
}

void RangeTracker::emit(const RangeTrack& tr, RangeSource s, double r, double d2, const char* what, uint32_t obj) const {
    if (trace) trace({tr.t, tr.id, s, tr.pe, tr.sigma(), tr.scale, r, d2, what, obj, tr.x[0], tr.x[1]});
}

void RangeTracker::update(const RangeSetIn& set) {
    const RangeSource src = set.source;
    // 0. every track to the set's capture
    for (auto& tr : tracks_) predict(tr, set.t);
    // 1. the observations in the map (MONO: divided by the scale of the track it goes to, applied below)
    struct M { double ox, oy, px, py, r, b; };
    std::vector<M> m(set.obs.size());
    RangeSetIn floored;   // GT: its own variance floors
    const RangeSetIn* sp = &set;
    if (src == RangeSource::GT) {
        floored = set;
        for (auto& o : floored.obs) { o.var_range = std::max(o.var_range, p_.gt_var_range); o.var_bearing = std::max(o.var_bearing, p_.gt_var_bearing); }
        sp = &floored;
    }
    const RangeSetIn& in = *sp;
    for (size_t i = 0; i < set.obs.size(); ++i) {
        const auto& o = in.obs[i];
        to_map(set.ex, set.ey, set.eh, o.ox, o.oy, m[i].ox, m[i].oy);
        to_map(set.ex, set.ey, set.eh, o.px, o.py, m[i].px, m[i].py);
        m[i].r = o.range > 0 ? o.range : std::hypot(m[i].px - m[i].ox, m[i].py - m[i].oy);
        m[i].b = std::atan2(m[i].py - m[i].oy, m[i].px - m[i].ox);
    }
    auto obs_range = [&](size_t i, const RangeTrack& tr) {
        return src == RangeSource::MONO ? m[i].r / std::max(1e-3, tr.scale) : m[i].r;
    };
    auto obs_var = [&](size_t i, const RangeTrack& tr) {
        const double s = src == RangeSource::MONO ? std::max(1e-3, tr.scale) : 1.0;
        return in.obs[i].var_range / (s * s);
    };
    const double gate = src == RangeSource::GT ? p_.gt_gate : p_.gate;
    // 2. association: seeded pairs first (gated), then the cheapest gated pairs
    std::vector<int> assign(set.obs.size(), -1);
    std::vector<char> taken(tracks_.size(), 0);
    std::vector<double> d2s(set.obs.size(), 0);
    for (size_t i = 0; i < set.obs.size(); ++i) {
        const uint32_t key = seed_key(src, set.obs[i]);
        if (!key) continue;
        for (size_t k = 0; k < tracks_.size(); ++k) {
            if (taken[k] || !tracks_[k].seeds.count(key)) continue;
            if (!groups_compatible(tracks_[k].group, set.obs[i].group)) continue;
            double d2;
            if (polar_update(tracks_[k], m[i].ox, m[i].oy, obs_range(i, tracks_[k]), m[i].b, obs_var(i, tracks_[k]),
                             in.obs[i].var_bearing, &d2, false) && d2 <= gate) {
                assign[i] = static_cast<int>(k); taken[k] = 1; d2s[i] = d2; break;
            }
        }
    }
    struct C { double d2; size_t i, k; };
    std::vector<C> cand;
    for (size_t i = 0; i < set.obs.size(); ++i) {
        if (assign[i] >= 0) continue;
        for (size_t k = 0; k < tracks_.size(); ++k) {
            if (taken[k] || !groups_compatible(tracks_[k].group, set.obs[i].group)) continue;
            double d2;
            if (polar_update(tracks_[k], m[i].ox, m[i].oy, obs_range(i, tracks_[k]), m[i].b, obs_var(i, tracks_[k]),
                             in.obs[i].var_bearing, &d2, false) && d2 <= gate)
                cand.push_back({d2, i, k});
        }
    }
    std::sort(cand.begin(), cand.end(), [](const C& a, const C& b) { return a.d2 < b.d2; });
    for (const auto& c : cand)
        if (assign[c.i] < 0 && !taken[c.k]) { assign[c.i] = static_cast<int>(c.k); taken[c.k] = 1; d2s[c.i] = c.d2; }
    // 3. the updates (and the mono scale learnt from a stereo-held track)
    const size_t n_before = tracks_.size();
    for (size_t i = 0; i < set.obs.size(); ++i) {
        const auto& o = in.obs[i];
        if (assign[i] < 0) continue;
        auto& tr = tracks_[assign[i]];
        if (src == RangeSource::MONO) {
            // learn: the track's range from the mono origin vs the raw mono range, only while stereo holds it INSIDE
            const bool stereo_fresh = set.t - tr.last_stereo < 0.25;
            if (stereo_fresh && tr.scale_learnt && m[i].r > 0.3 && std::sqrt(o.var_range) / m[i].r < p_.scale_mono_rel_max) {
                const double rt = std::hypot(tr.x[0] - m[i].ox, tr.x[1] - m[i].oy);
                if (rt > 0.3) {
                    const double sm = std::clamp(m[i].r / rt, p_.scale_min, p_.scale_max);
                    tr.scale = std::clamp(tr.scale + p_.scale_alpha * (sm - tr.scale), p_.scale_min, p_.scale_max);
                    double& g = gscale_.try_emplace(tr.group, 1.0).first->second;
                    g = std::clamp(g + p_.scale_alpha * (sm - g), p_.scale_min, p_.scale_max);
                }
            }
            ++tr.mono_hits;
        }
        double d2 = 0;
        polar_update(tr, m[i].ox, m[i].oy, obs_range(i, tr), m[i].b, obs_var(i, tr), o.var_bearing, &d2, true);
        tr.pe = tr.pe + (1.0 - tr.pe) * (o.confidence / 255.0);
        if (src == RangeSource::STEREO) {
            tr.last_stereo = set.t;
            // the stereo fix may teach the scale only from INSIDE the sector with a small variance (condition 1)
            tr.scale_learnt = o.sector == RangeSector::INSIDE && o.var_range < p_.scale_var_max;
        }
        if (src == RangeSource::GT || (src == RangeSource::STEREO && o.confidence >= p_.stereo_confirm_conf)) tr.confirmed = true;
        if (tr.pe >= p_.p_confirmed && src != RangeSource::MONO) tr.confirmed = true;
        if (tr.group == ClassGroup::UNKNOWN) tr.group = o.group;
        if (const uint32_t key = seed_key(src, o)) tr.seeds[key] = 1;
        tr.last_update = set.t; tr.ego_travel_since_update = 0;
        emit(tr, src, obs_range(i, tr), d2, "update", src == RangeSource::STEREO ? o.track_hint : o.object_id);
    }
    // 4. births from the unassociated
    for (size_t i = 0; i < set.obs.size(); ++i) {
        if (assign[i] >= 0) continue;
        const auto& o = in.obs[i];
        RangeTrack tr;
        tr.id = next_id_++;
        tr.group = o.group;
        tr.t = set.t; tr.born = set.t; tr.last_update = set.t;
        tr.scale = src == RangeSource::MONO ? group_scale(o.group) : 1.0;
        const double r = src == RangeSource::MONO ? m[i].r / tr.scale : m[i].r;
        tr.x = {m[i].ox + r * std::cos(m[i].b), m[i].oy + r * std::sin(m[i].b), 0, 0};
        const double vr = std::max(src == RangeSource::MONO ? o.var_range / (tr.scale * tr.scale) : o.var_range, p_.var_range_floor);
        const double vt = std::max(o.var_bearing, p_.var_bearing_floor) * r * r;
        const double c = std::cos(m[i].b), s = std::sin(m[i].b);
        tr.P.fill(0);
        tr.P[0] = vr * c * c + vt * s * s; tr.P[5] = vr * s * s + vt * c * c; tr.P[1] = tr.P[4] = (vr - vt) * c * s;
        const double sv = tr.group == ClassGroup::STATIC ? 0.3 : p_.v_init_sigma;
        tr.P[10] = tr.P[15] = sv * sv;
        if (src == RangeSource::STEREO) {
            tr.pe = p_.p_birth_stereo; tr.confirmed = o.confidence >= p_.stereo_confirm_conf; tr.last_stereo = set.t;
            tr.scale_learnt = o.sector == RangeSector::INSIDE && o.var_range < p_.scale_var_max;
        } else if (src == RangeSource::GT) {
            tr.pe = p_.p_birth_gt; tr.confirmed = true;
        } else {
            tr.pe = p_.p_birth_mono; tr.mono_hits = 1; tr.mono_sets = 0;
        }
        if (const uint32_t key = seed_key(src, o)) tr.seeds[key] = 1;
        tracks_.push_back(tr);
        emit(tracks_.back(), src, r, 0, "birth", src == RangeSource::STEREO ? o.track_hint : o.object_id);
    }
    // 5. misses (only where this source could have seen the track) and the MONO birth rule
    for (size_t k = 0; k < n_before; ++k) {
        auto& tr = tracks_[k];
        if (src == RangeSource::MONO && !tr.confirmed) {
            ++tr.mono_sets;
            if (tr.mono_hits >= 2 && tr.mono_sets <= 3) tr.confirmed = true;
            else if (tr.mono_sets >= 3 && tr.mono_hits < 2) tr.pe = 0;   // 2 hits in 3 sets, or gone
        }
        if (taken[k]) continue;
        if (could_see(src, tr, set)) { tr.pe *= 1.0 - p_.p_miss; emit(tr, src, 0, 0, "miss"); }
    }
    // the scale: a track without stereo for scale_decay_s takes its group's
    for (auto& tr : tracks_)
        if (set.t - tr.last_stereo > p_.scale_decay_s) tr.scale = group_scale(tr.group);
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const RangeTrack& tr) {
                      if (tr.pe >= p_.p_drop) return false;
                      emit(tr, src, 0, 0, "drop");
                      return true;
                  }), tracks_.end());
}

void RangeTracker::predict_to(double t, double ego_x, double ego_y) {
    const double travel = have_ego_ ? std::hypot(ego_x - last_ex_, ego_y - last_ey_) : 0.0;
    last_ex_ = ego_x; last_ey_ = ego_y; have_ego_ = true;
    for (auto& tr : tracks_) {
        predict(tr, t);
        tr.ego_travel_since_update += travel;
    }
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const RangeTrack& tr) {
                      const double age = t - tr.last_update;
                      const bool gone = tr.moving(p_.moving_v)
                          ? (age > p_.moving_life_s || tr.sigma() > p_.moving_sigma_max)
                          : (age > p_.static_life_s || tr.ego_travel_since_update > p_.static_travel_m);
                      if (gone) emit(tr, RangeSource::UNSET, 0, 0, "expired");
                      return gone;
                  }), tracks_.end());
}

}  // namespace trajplan
