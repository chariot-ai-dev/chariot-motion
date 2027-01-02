// share.hh: the way on, shared with the people there instead of stopping for each of them. The C++ form of the cockpit's share.py in
// chariot-workbench, the reference: the same numbers, the same answers (test/share_test.cc); why it is as it is stands there.
//
// Candidates: places aside of the line by 0.05 m, slants up to 35 degrees, five paces. Each is weighed against what every person does now and against
// the reply that is best for THEM, by the belief that they give way, and against a stop begun in half a second if nobody does.
//
// More than the reference: people known by their track's number, their motions' probabilities from outside, a line that moves with the chair (the last
// plan is taken over to it), a side asked for by the rules, a room asked for by the rules. Without these it is the reference.
#pragma once
#include <array>
#include <cstdint>

#include "planner/course.hh"
#include "planner/room.hh"

namespace planner {

struct Mover {
    double x = 0, y = 0, vx = 0, vy = 0, half = 0.25;
    bool wheels = false;
    uint32_t id = 0;                            // 0: told apart by their places
    const std::array<float, 4>* motions = nullptr;
};

class Share {
public:
    static constexpr int kLine = 128, kMost = 32, kWide = 135, kSlants = 7;
    struct Point { double x, y; };
    struct Out {
        double factor = 0, pace = 0;            // of the wished speed; m/s
        int person = -1;                        // the mover it goes slower for
        double touch = -1;                      // after so many m it is too narrow, with nobody there; -1: nowhere
        int n = 0;
        std::array<Point, kTicks + kLine> way{};        // of the outline's middle
    };
    struct Extra {
        bool moved = false;                     // the line is not the one of the plan before
        int side = 0;                           // 1: rather pass on the left, -1: on the right
        double spare = 0;                       // m of room it does not give up, if more than its own
    };

    Share(double half, double front, double rear);
    void forget();
    // (x, y, h): the outline's middle; line: where to. false: nothing can be said (a line too short or too long, no numbers).
    bool plan(const Point* line, int n, double x, double y, double h, double v, double wish, const Field&, const Mover*, int movers,
              double dt, Out&, const Extra&);
    bool plan(const Point* line, int n, double x, double y, double h, double v, double wish, const Field& f, const Mover* m, int movers,
              double dt, Out& o) { return plan(line, n, x, y, h, v, wish, f, m, movers, dt, o, Extra{}); }
    double gives(int mover) const;              // the belief that this mover of the last call gives way

private:
    using Row = std::array<double, kTicks>;
    struct Someone {
        Course course;
        double x = 0, y = 0, vx = 0, vy = 0, half = 0.25, wide = 0;     // wide: one on wheels is long along their way
        double gives = 0, told_a = 0, told_s = 0;
        bool told = false, soon = false;
        int side = 0, mover = -1;
        uint32_t id = 0;
    };
    struct Guess { Someone* q; Path keeps, replies; };
    struct Found { double least = 0, bare = 0, touch = -1; int who = -1; Row aside{}; };

    void met(const Mover*, int movers, double dt);
    void guess(Someone&, const Path& mine, const Field&, Guess&);
    double beside(double wx, double wy, double half) const;
    double beside(double wx, double wy, const Someone&, double ux, double uy) const;
    double part_of(const Guess&, int k, double x, double y, double ux, double uy, double nx, double ny, double still) const;
    double way_out(const Row& s, const Row& aside, double v, double to) const;
    void way(const Row& s, int cells, double d0, int slant, const Field&, double still, const Extra&, Found&);
    void on_line(double s, double& x, double& y, double& nx, double& ny) const;
    void take_over();

    const double half_, long_, tip_;
    // the line in even points, its left
    int np_ = 0;
    std::array<double, kLine> px_{}, py_{}, nx_{}, ny_{};
    std::array<Someone, kMost> people_{}, before_{};
    int n_people_ = 0;
    std::array<Guess, kMost> guess_{};
    int n_guess_ = 0;
    bool has_last_ = false;
    Row last_s_{}, last_a_{};
    Path last_{};
    double last_f_ = 0;
    // workspace of way()
    double room_[kTicks][kSlants][kWide], cost_[2][kTicks][kWide], total_[2][kSlants][kWide], next_[2][kSlants][kWide];
    int8_t came_[kTicks][2][kSlants][kWide];
    int most_[kTicks];
};

}  // namespace planner
