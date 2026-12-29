// range_tracker.hh: the planner's tracker of the SEPARATE range channel (spr SprRangeFeed). Plain C++17, no Theia type: TrajWorker converts the
// SprRangeSet. One CONSTANT-VELOCITY EKF per track in the planner's map frame (ENU); each observation is turned to
// the map with the ego pose at its stamp and updates its track in POLAR form about its own origin, with R =
// diag(var_range, var_bearing) as the producer gave them (floored). Confidence is EXISTENCE only, never R.
//
//   - association: per set (ONE source), the cheapest pairs first on the Mahalanobis distance (gate chi2_2 99 % =
//     9.21), class groups compatible; the producer's object_id / track_hint only SEED (a remembered pair is tried
//     first, still gated).
//   - birth: STEREO with confidence >= 200 confirms at once; GT confirms; MONO needs 2 hits in 3 of its sets.
//   - a miss lowers P_e only where that source could have seen the track: STEREO inside its sector between Z_min
//     (0.55 m, the two-pass matcher) and 8 m; an EDGE observation updates but never counts a miss; MONO in its
//     forward views outside the legs' shadow; GT within its range.
//   - the MONO SCALE (condition 1): s = mono range / stereo range, learnt only from INSIDE-sector pairs with
//     both variances small, an EMA per track and per class group, bounded 0.6..1.6; a new mono-only track starts from
//     its group's scale; without stereo for 5 s a track's scale decays to the group's; mono ranges are divided by s.
//   - life on prediction only: movers (|v| > 0.3 m/s) <= 1.0 s or until the position sigma exceeds 0.75 m; statics
//     <= 15 s / 3 m of the ego's travel; or P_e below p_drop.
//   - the trace (condition 5): every update (track, source, P_e, sigma, scale) for the run's csv.
#pragma once
#include <array>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace trajplan {

enum class RangeSource : uint8_t { UNSET = 0, GT = 1, MONO = 2, STEREO = 3 };
enum class RangeSector : uint8_t { UNSET = 0, INSIDE = 1, EDGE = 2, OUTSIDE = 3 };
enum class ClassGroup : uint8_t { UNKNOWN = 0, PERSON = 1, MOBILITY = 2, VEHICLE = 3, STATIC = 4 };

// SprClass -> the tracker's group (spr package.art: 9 person, 10 vehicle, 11 mobility; the rest static / unknown)
ClassGroup group_of_spr_class(uint32_t cls);
// two groups may be the same object (UNKNOWN matches any; vehicle never matches person)
bool groups_compatible(ClassGroup a, ClassGroup b);

struct RangeObs {                     // one SprRangeObs, base_link of its capture (x fwd, y left)
    uint32_t sensor = 0, object_id = 0, track_hint = 0;
    ClassGroup group = ClassGroup::UNKNOWN;
    double ox = 0, oy = 0;            // the ray's origin (m)
    double px = 0, py = 0;            // the measured point
    double range = 0, var_range = 0, var_bearing = 0;
    uint32_t confidence = 0;          // 0..255
    RangeSector sector = RangeSector::UNSET;
};
struct RangeSetIn {
    RangeSource source = RangeSource::UNSET;
    double t = 0;                     // the capture (s, sim time)
    double ex = 0, ey = 0, eh = 0;    // the ego (base_link) in the map at t
    std::vector<RangeObs> obs;
};

struct RangeTrackerParams {
    double gate = 9.21;               // chi2_2 99 %
    double q_person = 1.0, q_mobility = 1.0, q_vehicle = 2.0, q_static = 0.05, q_unknown = 0.5;   // m/s^2 (accel noise)
    double var_range_floor = 1e-4, var_bearing_floor = 1e-6;   // any source
    // GT gives 0, but its point (an object's NEAREST visible point) slides with the viewpoint by centimetres: its own
    // floors (NEAR-RANGE 2026-11-22: with 1 cm, 119 tracks for 5 objects)
    // NEAR-RANGE (2nd run): the point also JUMPS between faces when the object passes from one camera to the next (up to
    // its size): sigma 0.1 m / 0.03 rad and a wider gate for GT (5 sigma); ids still only seed
    double gt_var_range = 0.01, gt_var_bearing = 9e-4, gt_gate = 25.0;
    double gt_half_fov = 1.047;       // rad: GT counts a miss only ahead (+-60 deg, outside the legs' shadow)
    double v_init_sigma = 1.5;        // m/s: a new track's velocity sigma (a static group: 0.3)
    // existence
    double p_birth_stereo = 0.9, p_birth_mono = 0.4, p_birth_gt = 0.95;
    uint32_t stereo_confirm_conf = 200;
    double p_miss = 0.35;             // a miss where the source could have seen it: P_e *= (1 - p_miss)
    double p_drop = 0.1, p_confirmed = 0.5;
    // the sources' fields of view (base_link)
    double stereo_z_min = 0.55, stereo_z_max = 8.0, stereo_half_fov = 0.698;   // rad: 40 deg (the 80 deg pair view)
    double stereo_cx = 0.36, stereo_cy = 0.0;   // the front pair's centre (fl / fr at 0.36, +-0.28)
    double mono_range = 8.0, gt_range = 8.0;
    double shadow_x0 = 0.80, shadow_x1 = 2.42, shadow_hy = 0.22;   // the legs' shadow (no MONO miss inside)
    // the mono scale
    double scale_min = 0.6, scale_max = 1.6, scale_alpha = 0.2, scale_decay_s = 5.0;
    double scale_var_max = 0.04;      // m^2: the STEREO fix's variance below this to teach the scale
    double scale_mono_rel_max = 0.3;  // and the MONO range's relative sigma (sqrt(var) / range) below this ("both small":
                                      // a mono variance is ~(0.25 Z)^2, so its bound is relative)
    // life on prediction
    double moving_v = 0.3, moving_life_s = 1.0, moving_sigma_max = 0.75;
    double static_life_s = 15.0, static_travel_m = 3.0;
};

struct RangeTrack {
    uint32_t id = 0;
    ClassGroup group = ClassGroup::UNKNOWN;
    std::array<double, 4> x{};        // px, py, vx, vy (map)
    std::array<double, 16> P{};       // row-major
    double t = 0;                     // the state's time
    double pe = 0;                    // existence
    bool confirmed = false;
    double last_update = 0, last_stereo = -1e9, born = 0;
    double ego_travel_since_update = 0;
    double scale = 1.0;               // mono / stereo range
    bool scale_learnt = false;
    uint32_t mono_hits = 0, mono_sets = 0;   // birth by MONO: 2 hits in 3 sets
    std::map<uint32_t, uint32_t> seeds; // (source << 24 | object_id / hint) -> remembered
    double sigma() const;             // position sigma (sqrt of the larger eigenvalue)
    bool moving(double v_thr) const;
};

// Does a track go to the planner as an obstacle (the tracks ADD obstacles, never clear grid cells)? P_e >= 0.2; a
// tentative one only within `near_m` (confidence decides dropping, not stopping); a CONFIRMED STATIC one only when STEREO
// confirmed it (GT / MONO statics are already in the grid from the same evidence; on perception the grid is mono only)
// AND it DISAGREES with the grid (2026-11-22): no occupied grid cell within grid_agree_m + 2 sigma of it
// (cell_dist(x, y) = the distance to the nearest occupied cell, map frame; null = no grid: it disagrees)
bool adds_obstacle(const RangeTrack& tr, double dist_m, double near_m, double moving_v = 0.3,
                   const std::function<double(double, double)>& cell_dist = nullptr, double grid_agree_m = 0.15);

struct RangeTraceRow { double t; uint32_t track; RangeSource source; double pe, sigma, scale, range, d2; const char* what;
                       uint32_t obj = 0; double x = 0, y = 0; };   // obj: the observation's object_id (GT / MONO) or
                                                                        // track_hint (STEREO), 0 = none; x, y: the track (map)

class RangeTracker {
public:
    explicit RangeTracker(RangeTrackerParams p = {}) : p_(p) {}
    // the sets in STAMP order (a set older than the last one processed is predicted from the track's own time anyway)
    void update(const RangeSetIn& set);
    // every track predicted to t (the plan time); the ego's position for the static life rule
    void predict_to(double t, double ego_x, double ego_y);
    const std::vector<RangeTrack>& tracks() const { return tracks_; }
    double group_scale(ClassGroup g) const;
    std::function<void(const RangeTraceRow&)> trace;   // optional: every update / birth / drop
    void reset() { tracks_.clear(); next_id_ = 1; gscale_.clear(); }

private:
    void predict(RangeTrack& tr, double t) const;
    double q_of(ClassGroup g) const;
    bool polar_update(RangeTrack& tr, double ox, double oy, double r, double b, double vr, double vb, double* d2_out,
                      bool apply) const;
    bool could_see(RangeSource s, const RangeTrack& tr, const RangeSetIn& set) const;
    void emit(const RangeTrack& tr, RangeSource s, double r, double d2, const char* what, uint32_t obj = 0) const;
    RangeTrackerParams p_;
    std::vector<RangeTrack> tracks_;
    uint32_t next_id_ = 1;
    std::map<ClassGroup, double> gscale_;
    double last_ex_ = 0, last_ey_ = 0; bool have_ego_ = false;
};

}  // namespace trajplan
