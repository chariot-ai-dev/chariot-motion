// manoeuvre.hh: a way through a place where the simple plan finds none, or into a parking place, as a car does it: it swings out and backs up. A
// search over where the chair stands and which way it looks (hybrid A*), each move checked with the whole outline. The C++ form of the cockpit's
// manoeuvre.cc and manoeuvre.py in chariot-workbench. It may take long, so it works in portions: one in every step while the chair stands.
//
// Other than there: the map of the planner (cells of 0.10 m, not 0.025), no plants that give way, one room after the other and not at once, and the
// bend of the number table (0.8 m, there 0.5 m): what fits there may not fit here.
#pragma once
#include <array>
#include <cstdint>
#include <memory>

#include "chair/chair.hh"
#include "planner/room.hh"

namespace planner {

class Manoeuvre {
public:
    enum class State : uint8_t { none, runs, found, failed };
    static constexpr int kPoses = 800, kLegs = 24;
    struct Leg { int dir = 1, from = 0, n = 0; };               // n poses from `from` on; the first is where it stands

    Manoeuvre();
    ~Manoeuvre();
    // On along a line (places of the outline's middle), at least kPast m of it, behind what is narrow.
    bool along(const Room&, const chair::Pose2& start, const double (*line)[2], int n);
    // base_link to a place near by, whichever way it looks then.
    bool to(const Room&, const chair::Pose2& start, double x, double y);
    // Back along the places it came by, the newest last: out again the way it went in.
    bool back(const chair::Pose2* been, int n);
    // Into a pose, exactly. correct: it is nearly there: a little out and straight in again, if that is enough.
    bool into(const Room&, const chair::Pose2& start, const chair::Pose2& goal, bool correct);
    State go_on(const Room&, int looks);        // one portion: so many looks at the whole outline, and at most the few hundred more of a last shot
    State state() const { return state_; }
    void forget() { state_ = State::none; n_legs_ = n_poses_ = 0; }
    int legs() const { return n_legs_; }
    const Leg& leg(int i) const { return legs_[i]; }
    const chair::Pose2* poses(const Leg& l) const { return poses_.data() + l.from; }
    int looked() const { return looked_all_; }
    const chair::Pose2& start() const { return start_; }        // where it stood when the search began: it holds from there only

private:
    static constexpr double kPast = 2.6;
    static constexpr int kNodes = 150000, kTable = 1 << 19, kLine = 128;
    struct Node { float x, y, h, cost; int from; int8_t kind; };
    struct Item { float f; int at; };
    struct Need { double edge, thing; };
    void start_try(const Room&);
    bool free(const Room&, double x, double y, double h, double& least) const;
    double on(double x, double y, double h, double& beside, double& off) const;
    int* slot(double x, double y, double h);
    bool shot(const Room&, const Node&, const chair::Pose2& goal, double step, int pieces, int& n);
    void finish(int at, int shot_poses);
    void put(const chair::Pose2&, int kind);
    bool correct(const Room&, int which);
    static constexpr int kCorrects = 12;

    State state_ = State::none;
    chair::Pose2 a_, b_, start_;                // it searches from a_ to b_; away: from the goal out to the start, driven the other way round
    bool to_pose_ = false, away_ = false, to_place_ = false;
    int correct_ = kCorrects;                   // the next short correction to look at; kCorrects: none left
    mutable int left_ = 0, spent_ = 0;          // looks left in this portion, and used in this try
    int try_ = 0, n_nodes_ = 0, n_heap_ = 0, looked_ = 0, looked_all_ = 0, n_line_ = 0, n_legs_ = 0, n_poses_ = 0;
    double step_ = 0.1, turn_ = 0.0625, begin_ = 0, past_ = 0, back_ = 4;
    Need need_{};
    Room::Least now_{};                         // where the chair stands
    std::array<std::array<double, 4>, kLine> line_{};           // x y heading m
    std::array<Leg, kLegs> legs_{};
    std::array<chair::Pose2, kPoses> poses_{};
    struct Shot { chair::Pose2 p; int kind; };
    std::array<Shot, 400> shot_{};
    struct Large;                               // the nodes: some MB, once
    std::unique_ptr<Large> large_;
};

}  // namespace planner
