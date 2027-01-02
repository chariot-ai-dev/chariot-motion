// motion.hh: what the chair can drive: the way to come to rest, a line steered as a car steers, and the speeds along it by the room that is left.
// Every limit is from chair/numbers.hh.
#pragma once
#include <array>

#include "chair/chair.hh"
#include "planner/room.hh"

namespace planner {

struct State { chair::Pose2 p; double v = 0, w = 0; };                  // of base_link, odom

// The chair's axle along a line, driven in one direction. Points kStep apart.
struct Lane {
    static constexpr int kMost = 240;
    static constexpr double kStep = 0.05;
    int dir = 1, n = 0;                         // 1 ahead, -1 back
    bool ends = false;                          // it stands at the last point (the goal, the end of a leg); false: the line goes on
    bool slows = false;                         // its bends ask for less speed than it has now
    std::array<double, kMost> x{}, y{}, h{}, k{};                        // k: change of heading per metre driven ahead (w = k v, v with its sign)
    chair::Pose2 at(double s) const;
    double bend(double s) const;
};

// Someone who goes on as now: odom, t from the plan's start.
struct Passer { double x = 0, y = 0, vx = 0, vy = 0, r = 0.25; uint32_t id = 0; };

State after(const State&, double dt);           // in dt s, going on as now

// How the chair comes to rest: at once, on the bend it is on (or a nearby one that hits nothing, if there is a map). Never fails; fills plan.stop.
void rest(const State&, const Room*, const Passer*, int passers, chair::Plan&);
// The same along a lane that is being driven.
void rest(const State&, const Lane&, chair::Plan&);

// Steers from the state along `way` (places of the outline's middle), ahead; speed: about how fast now,
// later: as soon as it can have braked to that; the slower, the sharper it can begin a bend. length: m at most.
void steer(const State&, const double (*way)[2], int n, double speed, double later, double length, bool ends, Lane&);
// Steers along poses of the axle with their direction, as exactly as it can: a leg of a manoeuvre. from: the pose next to the chair; moved on.
void steer(const State&, const chair::Pose2* leg, int n, int dir, int& from, Lane&);

// came: back along the way it came by: the room round the outline counts as ever, the spare round the box does not, for it was there
// since, thing, edge: it drives with something in the box already, for so many m, and had so much room when that began. Measured anew at every step the room
// would be a little less each time, and that taken for what it began with: so it would slide along a thing, nearer and nearer.
// comes: slower beside people as well who come by themselves; hard: down to v with decel_sure.
struct Bounds { double v = 0; bool manoeuvre = false, parks = false, came = false; double since = 0, thing = 1e9, edge = 1e9; bool comes = false, hard = false; };                // m/s, at most; a manoeuvre is at creep speed all the way; parks: the true shape is kept clear, not the driving box
enum class Held : uint8_t { no, thing, edge, person };
struct Drive {
    bool ok = false;                            // false: it cannot even stop before what is in the way
    double length = 0;                          // m driven within the plan
    double free = 0;                            // m along the lane without anybody: to what is in the way, or its end
    Held held = Held::no; uint32_t who = 0;     // what it stops or slows for
};
// Speeds along the lane: fills plan.way. Nearer to things, edges and people slower, as the table says; it stands before what it must not touch, and
// can stop at any time before all that is known.
Drive drive(const State&, const Lane&, const Bounds&, const Room&, const Passer*, int passers, chair::Plan&);

// Whether plan.way holds all of this: the same rules, asked of finished points. For what the solver gives.
bool holds(const State&, const chair::Plan&, int dir, const Bounds&, const Room&, const Passer*, int passers);

// m between the outline at a pose and a round person; ahead: how much of the direction to them is ahead, -1 to 1
double gap(const chair::Pose2&, double x, double y, double r, double& ahead);
// How near those come who cross the chair's way, if they go on as they do and give way to nobody, and the chair drives this plan: its way, else its way to stop;
// and stands where that ends, for standing in their way is no better. m, at most 1.
double crossed(const State&, const chair::Plan&, const Passer* who, int passers);

}  // namespace planner
