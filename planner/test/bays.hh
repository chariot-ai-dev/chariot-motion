// bays.hh: the places to park in that the tests share.
#pragma once
#include <functional>

#include "planner/test/world.hh"

namespace bays {
using namespace world;
const struct { const char* how; chair::Pose2 from, to; } cases[] = {
    {"nose", {0, 0, 0}, {3.0, 1.35, chair::kPi / 2}}, {"back", {0, 0, 0}, {3.0, 2.05, -chair::kPi / 2}}, {"side", {0, -0.3, 0}, {2.7, 1.35, 0}}};
// a passage 2.6 m wide and a bay in its left wall: 1.2 m wide and 1.4 m deep, or 2.6 m long and 1.05 m deep
inline std::function<Cell(double, double)> bay(bool side) {
    return [=](double x, double y) {
        const bool way = y > -1.6 && y < 0.95, in = side ? std::abs(x - 3.05) < 1.3 && y > 0 && y < 2.0 : std::abs(x - 3.0) < 0.6 && y > 0 && y < 2.4;
        return way || in ? Cell{} : wall();
    };
}
}  // namespace bays
