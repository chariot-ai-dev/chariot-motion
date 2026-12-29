// trajplan/lanemap.hh — the LANE MAP reader: ONE reader of tools/xodr_lanes.py's
// file (format in that tool's docstring and docs/PLANNER.md 3.1). The planner
// and the viz (VIZ.md 8.4) both link @wayplan//trajplan:lanemap: no second
// copy of the map logic. Plain C++17, no dependency.
#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace trajplan {

struct Pose {
    double x = 0, y = 0, heading = 0;
};

double wrap_pi(double a);

// CARLA world (UE: y right, yaw + clockwise, deg, actor origin) -> ENU rear axle.
Pose carla_to_enu_rear(double x, double y, double yaw_deg, double rear_offset);

// ---- the lane map -----------------------------------------------------------
struct Lane {
    int id = -1;
    std::string road;
    int section = 0, lane_id = 0;
    bool junction = false;
    double speed = 0;                 // m/s, the lane's limit
    std::vector<double> x, y, s;      // centre polyline, driving order; s from 0
    std::vector<double> width;        // lane width at each point, m (v1 map: empty)
    std::vector<int> succ;
    int left = -1, right = -1;        // same-direction neighbours, driver's sense (v2)
    int opposite = -1;                // across the centre line, the other way (v2)
    double length() const { return s.empty() ? 0 : s.back(); }
};

struct LanePos {
    int lane = -1;
    double s = 0;                     // along the lane
    double lateral = 0;               // + left of the centre
    double heading_err = 0;           // ego heading - lane heading
    bool ok() const { return lane >= 0; }
};

class LaneMap {
public:
    bool load(const std::string& path, std::string* err = nullptr);
    const std::string& name() const { return name_; }
    int version() const { return version_; }
    const std::vector<Lane>& lanes() const { return lanes_; }
    const Lane& lane(int i) const { return lanes_[static_cast<size_t>(i)]; }
    // The lane the ego is on: nearest centre point among lanes whose direction
    // agrees with the heading (|err| < 60 deg); `hint` (the last lane and its
    // successors) wins ties within 1 m, so a junction's overlap stays stable.
    LanePos localize(const Pose& p, int hint = -1) const;
    // The same with a committed lane CHAIN (the previous reference's lanes, in
    // order): the first chain lane within 1 m of the best wins, so a
    // junction's overlapping connecting lanes never flip the decision taken.
    LanePos localize(const Pose& p, const std::vector<int>& chain) const;
    // The pose projected on ONE lane (no heading or distance filter): a lane
    // change's target.
    LanePos project(const Pose& p, int lane) const;
    // Lane direction at s.
    double heading_at(int lane, double s) const;
    // The successor at a fork: "straight" (least heading change over the
    // successor's first 15 m), "left", "right".
    int choose_successor(int lane, const std::string& policy) const;

    // the lanes with a point within ~1 cell (10 m) of (x, y): a spatial grid,
    // so localization on a city map (Town12/13: ~8000 lanes) stays cheap
    std::vector<int> lanes_near(double x, double y) const;

private:
    std::string name_;
    int version_ = 0;
    std::vector<Lane> lanes_;
    static constexpr double kCell = 10.0;
    std::unordered_map<int64_t, std::vector<int>> grid_;
    static int64_t cell_key(int64_t cx, int64_t cy) { return (cx << 32) ^ (cy & 0xffffffff); }
};

}  // namespace trajplan
