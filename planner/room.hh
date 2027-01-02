// room.hh: how much room there is, as maps of metres: to the nearest thing, to the nearest road, edge or unseen ground, and the softer
// one that the sharing of the way looks at. Made anew for every map, from the part of it round the chair.
//
// Not seen is not free: outside of the map, and in a cell nobody has seen, there is no room. Cells of persons and vehicles
// are left to the tracks, but only if a track is there; without one they are a thing.
#pragma once
#include <array>
#include <cstdint>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace planner {

struct Body { double x, y, r; };                // where a tracked person or vehicle was at the map's time, odom

// A map of metres, asked along straight rows of points.
struct Field {
    virtual ~Field() = default;
    // out[i] = m of room at (x + i dx, y + i dy), i < n
    virtual void row(double x, double y, double dx, double dy, int n, double* out) const = 0;
};

class Room : public Field {
public:
    static constexpr int kSide = 192;           // cells
    static constexpr double kReach = 8.0;       // m around the chair's middle
    static constexpr double kClose = 1.3;       // m: nearer, unseen ground pushes as an edge does; farther off it is often only not seen yet
    static constexpr double kLater = 0.2;       // m it then counts farther away. It is no way there either (clear(), strict)

    // false: not a map that can be used. `now`: where the chair is (its own place counts as seen).
    bool take(const chair::MapView&, const chair::Pose2& now, const Body*, int bodies, uint32_t uses);
    bool valid() const { return nx_ > 0; }

    void row(double x, double y, double dx, double dy, int n, double* out) const override;      // the soft one
    // m from the chair's outline; negative: in it, or off the map. clear: nothing of either is in the driving box and kMore round it; slim: nor in
    // the true shape (the outline and the circles the casters' wheels can swing in) with park_room and
    // kMore more, never wider than the driving box.
    // The last check before the wheels refuses what comes into the box, or while parking into the shape: a way that does is none.
    // still_*: the same with kStill in place of kMore. A way is looked for with all of the spare, and driven as long as some of it is left: the chair does
    // not follow to the centimetre, and what it is off must not end a way that the last check lets pass.
    struct Least { double edge, thing; bool clear = true, slim = true, still_clear = true, still_slim = true; };
    static constexpr double kMore = chair::num::plan_spare, kStill = kMore / 3;
    Least at(double x, double y) const;         // strict, of a point in odom
    Least hull(const chair::Pose2&) const;      // strict, of the whole outline
    // the strict room of a point and the direction in which it grows, odom: for the solver's half-planes
    double slope(double x, double y, double& gx, double& gy) const;
    // the room without unseen ground: a place may be looked for through it, for it will be seen on the way there. And whether it is seen.
    double known(double x, double y) const;
    bool seen(double x, double y) const;
    // age in s (at the map's time) below which `part` of the cells in a strip before (dir 1) or behind the outline are; 1e9: unseen
    double age(const chair::Pose2&, int dir, double part) const;
    double need_edge = chair::num::road_stop;   // what slope() leaves to an edge, as more than to a thing

private:
    void far(const uint8_t* block, float* out);
    template <class T> double ask(const T& map, double u, double v, double outside) const;
    void cells(double x, double y, double& u, double& v) const {
        const double a = x - pose_.x, b = y - pose_.y;
        u = (c_ * a + s_ * b - x0_) / res_; v = (-s_ * a + c_ * b - y0_) / res_;
    }
    using Plane = std::array<float, size_t(kSide) * kSide>;
    using Bits = std::array<uint8_t, size_t(kSide) * kSide>;
    int nx_ = 0, ny_ = 0;
    double res_ = 0.1, x0_ = 0, y0_ = 0, c_ = 1, s_ = 0;
    chair::Pose2 pose_;
    Plane thing_{}, edge_{}, known_{}, soft_{}, work_{};
    Bits is_thing_{}, is_edge_{}, is_unseen_{}, is_close_{}, age_{};
};

}  // namespace planner
