// Built without the generated program: there is no such stage.
#ifndef CHAIR_SOLVER
#include "planner/solver/solver.hh"

namespace planner {
struct Solver::Inside {};
Solver::Solver(uint64_t (*)()) {}
Solver::~Solver() = default;
bool Solver::ready() const { return false; }
Solver::Result Solver::improve(const State&, int, const Bounds&, const Room&, const Passer*, int, uint64_t, chair::Plan&) { return Result::none; }
int Solver::iterations() const { return 0; }
int Solver::status() const { return -1; }
}  // namespace planner
#endif
