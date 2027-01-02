// course.hh: where a person or one on wheels goes, from places measured one after the other: a filter with four motions at once (an IMM: a
// Kalman filter for each, mixed by how well each explains what was measured): on, left, right, stops. The C++ form of the cockpit's course.py
// in chariot-workbench, the reference: the same numbers, the same answers (test/share_test.cc).
#pragma once
#include <array>

namespace planner {

constexpr int kTicks = 21;                      // times ahead: 0 to 5 s, every 0.25 s
constexpr double kTick = 0.25;
struct Path { std::array<double, kTicks> x{}, y{}; };

class Course {
public:
    enum Motion { on, left, right, stops };
    void begin(double x, double y, double vx, double vy, bool wheels);
    void see(double x, double y, double dt);
    void believe(const std::array<float, 4>&);  // the motions' probabilities from elsewhere
    void at(double out[4]) const;               // x, y, vx, vy
    double aside(Motion&) const;                // the belief in what they most likely do instead of going on
    void way(Motion, Path&) const;              // where they are after each tick, if they do that
    double bx = 0, by = 0;                      // m/s: the way they are on

private:
    void to(double out[4][2]) const;            // the speed each motion is drawn to
    bool wheels_ = false;
    double x_[4][4]{}, p_[4][4][4]{}, mu_[4]{}, age_ = 0;
};

}  // namespace planner
