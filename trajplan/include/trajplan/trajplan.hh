// trajplan: the pure parts of the trajectory planner of the driving stack.
// A plain C++17 library: no Theia, CARLA or ROS type. Frame: ENU "map"
// (x east, y north, heading CCW from +x), poses at the REAR-AXLE centre, the
// Trajectory contract's frame.
//
//   LaneMap      the lane graph (tools/xodr_lanes.py output): driving lanes as
//                centre polylines in driving order + successors
//   Reference    the lane ahead from the ego: path (x, y, heading, curvature,
//                s), the lane's limit, the speed profile (the FIXED command:
//                keep the lane at the speed limit)
//   obstacles    what stands on the reference: grid_limit (occupied cells),
//                path_obstacles (boxes), apply_caution
// The prototype's Planner, its OCP (IPOPT, CasADi) and its road rules are not
// here: MIGRATION.md.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "trajplan/lanemap.hh"

namespace trajplan {

// ---- the reference ----------------------------------------------------------
struct RefPoint {
    double x, y, heading, curvature, s;
    double v_limit;                   // the lane's limit and the curve's, m/s
    int lane;
};

struct ProfileParams {
    double v_max = 0;                 // cap on the map's limit (0 = none)
    double accel = 1.0, decel = 2.0, lat_accel = 2.0;
    double ds = 0.5;                  // path resolution
    double settle_s = 2.0;            // lateral offset decays over this time
    double settle_min_m = 10.0;       // ... but over at least this distance (the car: 10 m; the chair 2 m)
    double settle_v_min = 3.0;        // ... at no less than this speed (m/s; the car: 3; the chair 1)
    bool path_curve_speed = false;    // also cap the speed by the PLANNED path's own curvature, sqrt(lat_accel / |k|)
                                      // (the chair: the reference's +-1 m heading window misses a sidewalk corner's
                                      // tight end; the car: off = bit-identical)
    std::string junction = "straight";
};

struct Reference {
    std::vector<RefPoint> pts;        // from the ego's projection, ds apart
    std::vector<int> lanes;           // the lane chain followed
    double lateral0 = 0;              // the start's offset from the centre (+ left)
    double heading0 = 0;              // the start's heading relative to the lane
    // Point at arc length s (linear interpolation; clamps).
    RefPoint at(double s) const;
    double length() const { return pts.empty() ? 0 : pts.back().s; }
};

// The lane ahead from lane position `lp`, `length` metres: follows the
// committed `chain` where it continues, else successors by the junction
// policy; stops early at a dead end. Curvature is from the smoothed heading
// (a 2 m window). lp.s beyond the lane's end carries onto the successor.
// The reference AGAINST a lane's direction (G5: borrowing the opposite lane):
// from the start projected on `lane`, backwards through its predecessors.
Reference build_reference_reverse(const LaneMap& m, const Pose& start, int lane, double length,
                                  const ProfileParams& pp);
void finish_reference(Reference& ref, const std::vector<double>& xs, const std::vector<double>& ys,
                      const std::vector<double>& vl, const std::vector<int>& ln, const ProfileParams& pp);
Reference build_reference(const LaneMap& m, const LanePos& lp, double length,
                          const ProfileParams& pp, const std::vector<int>& chain = {});

// ---- obstacles and the behaviour command ----------------------------------
// An obstacle in the map frame (ENU), box centre at the ground; velocity in the
// map frame; `stamp` = the sim time it was observed (predicted at constant
// velocity from there).
struct Obstacle {
    uint32_t id = 0;
    int cls = 0;                      // SprClass
    double x = 0, y = 0, yaw = 0;
    double vx = 0, vy = 0;
    double ax = 0, ay = 0;            // estimated by the planner from successive sets (filtered)
    double half_x = 0, half_y = 0;
    double stamp = 0;
    bool is_static = false;           // a static object of the perception frame
};

// An obstacle on the reference path.
struct PathObstacle {
    uint32_t id;
    double s_rear;                    // its rear along the path at the plan's start, m
    double v;                         // its speed along the path, m/s (>= 0)
    double d;                         // its centre's lateral offset from the path
    double time_gap, min_gap;         // the IDM's T and s0 for it
    bool virtual_stop;                // a STOP_AT / YIELD point, not an object
    int kind = 0;                     // PathObstacle::LEAD | STATIC | STOP_LINE | CROSSING
    enum { LEAD = 1, STATIC = 2, STOP_LINE = 3, CROSSING = 4 };
};

struct ObstacleParams {
    double ego_front = 3.8;           // rear axle -> front bumper, m (vehicle file)
    double ego_half_width = 1.08;     // m (model3)
    double ego_rear = 1.0;            // rear axle -> rear bumper, m (the swept footprint; the chair ~0.35)
    double lat_margin = 0.3;          // m: in the path if the boxes overlap with this margin
    double time_gap = 1.5;            // s, the default following gap
    double min_gap = 4.0;             // m, bumper to bumper at a stop / in a queue
    double caution_v = 3.0;           // m/s: passing a WAITING small road user (a cyclist or a
                                      // pedestrian, box < caution_size) near the path edge (G9)
    double caution_lat = 3.0;         // m beyond the path band it counts as near the edge
    double caution_size = 1.3;        // m: the largest half extent of a "small" road user
    double pass_still_s = 2.0;        // G10: a never-moving blocker still this long -> pass it
    double pass_under_way_s = 3.0;    // the ego UNDER WAY >= this while it stood still, or
    double pass_stood_s = 10.0;       // the ego STOOD behind it (gap < pass_wait_gap) >= this
    double pass_wait_gap = 10.0;
    double hazard_offset = 0.5;       // m: a single lane's stopped car is a lead (queue) unless offset
    double hazard_yaw = 0.26;         // rad (15 deg) or askew from its lane, or a static object
    double pass_range = 60.0;         // m: within this (bumper gap) the planner may pass on its own
    double gap_after = 3.0;           // s (G2): a mover must reach a conflict >= this after
                                      // the ego cleared it (a merge: >= this headway behind the ego)
    double gap_before = 1.0;          // s: or have cleared it this long before the ego arrives
    double gap_ignore = 10.0;         // s: movers reaching the path later than this are ignored
    double ego_accel = 1.0;           // m/s^2: the ego's timing model at a conflict
    double stop_line_gap = 0.5;       // m, the front bumper before a STOP_AT point (the IDM's aim)
    double static_range = 20.0;       // m: static objects beyond this from the ego are ignored (seen boxes are trusted within it)
    double grid_range = 35.0;         // m: occupied grid cells beyond this from the ego are ignored (grid_limit)
    int grid_min_cells = 3;           // cells inside the ego's swept box that make it a stop (one phantom does not)
    // Cells under the ego as it stands are its own body, not obstacles. The body, when it is SMALLER than the box swept
    // above (a safety box): only cells that lie wholly inside the body are ignored, the rest of the box stops the ego.
    // < 0: the body is ego_front / ego_rear / ego_half_width.
    double body_front = -1, body_rear = -1, body_half_width = -1;
    double grid_cell_half = 0.2;      // m: half a grid cell (road 0.40 m; wc 0.05): a cell's near face, not its centre
    double hard_gap = 1.0;            // m: the HARD cap behind an object (a line: 0, at the line)
    double decel_max = 4.0;           // m/s^2, the IDM's hardest (the OCP's bound)
    double cross_horizon = 6.0;       // s: a mover crossing into the path within this = a stop
    double cross_margin = 1.0;        // m, before its crossing point
    double change_min = 30.0;         // m, a lane change's length: max(change_min, v * change_s)
    double change_s = 3.0;
};

// The obstacles on the reference path (in the path: the boxes overlap laterally
// with the margin), predicted to time t.
// `inconsistent` counts static objects over the ego's own footprint (dropped).
// G4: a BOUNDARY polyline (SprFrameHeader.boundaries: a cone / barrier line, a fence,
// a guard rail; map frame) as STATIC obstacles: one thin oriented box per segment
// (half width half_w), ids id_base + k. The planner treats them as static objects
// (the exact swept test, static_range, the zone of a pass).
std::vector<Obstacle> boundary_obstacles(const std::vector<double>& xs, const std::vector<double>& ys,
                                         uint32_t id_base, double stamp, double half_w = 0.15);

// Caution (G9): a waiting small road user near the path edge ahead could step or
// ride into it at any moment: the reference's speed limit drops to caution_v
// within +-5 m of its projection (the profile slows down ahead of it at the
// comfort decel, so the ego can still stop if it moves). Returns how many.
int apply_caution(Reference& ref, const std::vector<Obstacle>& obs, double t, const ObstacleParams& op);

// An occupied cell of the perception grid (SPR), map frame: its centre.
struct GridCell { double x = 0, y = 0; };

// The grid as a static obstacle: the ego's footprint (front ego_front, rear ego_rear, half width + lat_margin)
// walked along the path; at the first point where it holds >= op.grid_min_cells cells (within op.grid_range of the
// path's start; none over the ego's own body as it stands, ObstacleParams::body_*), ONE STATIC PathObstacle (id `id`) whose s_rear is
// the nearest of those cells' near faces along the path, measured from the rear axle at the path's start, CLAMPED to
// >= 0: a hit is never reported clear, however near (the IDM then holds; an obstacle at the bumper = gap <= 0).
// False only when no point of the path within range holds the cells.
// Direction: the path's own heading leads. REVERSE: pass the reversed reference (points behind the ego, headings
// turned by pi) with ego_front / ego_rear swapped. A turn IN PLACE (path length ~0) is not swept here: test the
// footprint's circle at the pose with the caller's cells (radius hypot(max(front, rear), half width + margin)).
bool grid_limit(const Reference& ref, const std::vector<GridCell>& cells, const ObstacleParams& op,
                PathObstacle* out, uint32_t id = 900000, std::vector<GridCell>* hit = nullptr);   // hit: the cells that stop it

std::vector<PathObstacle> path_obstacles(const Reference& ref, const std::vector<Obstacle>& obs,
                                         double t, const ObstacleParams& op, int* inconsistent = nullptr,
                                         double ego_v = -1);

}  // namespace trajplan
