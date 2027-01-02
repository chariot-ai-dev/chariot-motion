// solver.hh: the optimal-control stage. It takes a way that can be driven (the candidate) and gives a smoother one that can be driven, or nothing.
// The program itself is generated C (planner/solver/generate.py: CasADi writes it, FATROP and BLASFEO solve it); without it (built without
// PLANNER_WITH_SOLVER) this stage always says "none", and the planner drives its candidate.
#pragma once
#include <cstdint>
#include <memory>

#include "planner/motion.hh"

namespace planner {

class Solver {
public:
    enum class Result : uint8_t { none, good, late, failed, refused };          // refused: solved, but it does not hold what was asked
    Solver();
    ~Solver();
    bool ready() const;
    // plan.way: the candidate in, and on `good` the better way out; else it is untouched. late: it took more
    // evaluations than are allowed: counted, not timed
    Result improve(const State&, int dir, const Bounds&, const Room&, const Passer*, int passers, chair::Plan& plan);
    int iterations() const;
    int status() const;

private:
    struct Inside;
    std::unique_ptr<Inside> in_;
};

}  // namespace planner
