// route.hh: a line from the chair to the goal over the map: straight if that is free, else the cheapest way round what stands there (A* over
// places 0.2 m apart). It says only which way is on: the sharing and the speeds come after it, and nothing of it is a permission to drive.
#pragma once
#include <array>

#include "chair/chair.hh"
#include "planner/room.hh"

namespace planner {

class Route {
public:
    static constexpr int kMost = 60;            // points
    static constexpr double kFar = 7.0;         // m: a goal farther off is looked for in its direction, so far
    struct Line { int n = 0; bool whole = false, moved = false; double p[kMost][2]; };      // whole: it ends at the goal
    // From (x, y), the outline's middle. false: no line. The one before is kept as long as it is free, so the chair does not waver.
    bool find(const Room&, double x, double y, double heading, const chair::Pose2& goal, Line&);
    void forget() { last_.n = 0; }

private:
    static constexpr int kSide = 84;
    static constexpr double kStep = 0.2;
    bool free(const Room&, double x0, double y0, double x1, double y1, double room) const;
    bool around(const Room&, double x, double y, double gx, double gy);
    struct Item { float f; int at; };
    std::array<float, size_t(kSide) * kSide> cost_{}, extra_{};
    std::array<int, size_t(kSide) * kSide> from_{};
    std::array<Item, size_t(kSide) * kSide * 8> heap_{};
    Line last_;
    chair::Pose2 goal_;
};

}  // namespace planner
