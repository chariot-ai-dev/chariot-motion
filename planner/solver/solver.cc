// The optimal-control stage with FATROP (BSD-2-Clause, parts from IPOPT EPL-2.0) on BLASFEO (BSD-2-Clause), through FATROP's C interface. The
// problem's functions are stages.c, written by generate.py.
// Only with CHAIR_SOLVER defined, which says that FATROP is there to link; else none.cc is the stage.
#ifdef CHAIR_SOLVER
#include "planner/solver/solver.hh"

#include <fatrop/ocp/OCPCInterface.h>

#include <algorithm>
#include <array>
#include <cmath>

#include "planner/solver/stages.h"

namespace planner {
namespace num = chair::num;
namespace {
constexpr int K = 24;                           // stages, 0.2 s apart: every second point of a way
constexpr double kDt = 0.2, kInf = INFINITY;
constexpr int NX = 5, NU = 2, kMostRows = 16, kMostIterations = 40;
constexpr int kMostEvaluations = 4 * kMostIterations;
constexpr double kDisc = num::hull_side;        // m, the radius of the two discs that stand for the chair before persons
constexpr double kBand = num::thing_slow;       // m to a thing (an edge: 0.1 more) that are kept if the candidate keeps them

using Eval = decltype(&chair_step_cost);
struct Kind { int nu, rows; Eval cost, gradient, limits, slopes, bends; };
const Kind kFirst{2, CHAIR_LIMITS_FIRST, chair_first_cost, chair_first_gradient, chair_first_limits, chair_first_slopes, chair_first_bends};
const Kind kStep{2, CHAIR_LIMITS_STEP, chair_step_cost, chair_step_gradient, chair_step_limits, chair_step_slopes, chair_step_bends};
const Kind kLast{0, CHAIR_LIMITS_LAST, chair_last_cost, chair_last_gradient, chair_last_limits, chair_last_slopes, chair_last_bends};
const Kind& kind(int k) { return k == 0 ? kFirst : k == K - 1 ? kLast : kStep; }
static_assert(CHAIR_LIMITS_STEP <= kMostRows, "the rows");

// one step of half a stage, as the plan's points are apart
void move(std::array<double, NX>& x, double a, double b, double dt) {
    const auto f = [&](const std::array<double, NX>& q) { return std::array<double, NX>{q[3] * std::cos(q[2]), q[3] * std::sin(q[2]), q[4], a, b}; };
    const auto add = [&](const std::array<double, NX>& q, const std::array<double, NX>& d, double t) { auto r = q; for (int i = 0; i < NX; ++i) r[i] += t * d[i]; return r; };
    const auto k1 = f(x), k2 = f(add(x, k1, dt / 2)), k3 = f(add(x, k2, dt / 2)), k4 = f(add(x, k3, dt));
    for (int i = 0; i < NX; ++i) x[i] += dt / 6 * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
}
}  // namespace

struct Solver::Inside {
    int looks = 0;                              // evaluations of the cost in this solve
    bool late = false;
    FatropOcpCInterface api{};
    FatropOcpCSolver* solver = nullptr;
    std::array<std::array<double, CHAIR_ROW>, K> row{};
    std::array<std::array<double, kMostRows>, K> lo{}, hi{};
    std::array<std::array<double, NX>, K> x{};  // the candidate: where it begins
    std::array<std::array<double, NU>, K> u{};
    std::array<double, NX> start{};
    int iterations = 0, status = -1;

    static Inside& of(void* p) { return *static_cast<Inside*>(p); }
    ~Inside() { if (solver) fatrop_ocp_c_destroy(solver); }
    // FATROP bounds its iterations, not what a search along its step takes; its convergence check reads max_iter each time, so the next one ends it.
    void look() { if (!late && ++looks > kMostEvaluations) { late = true; fatrop_ocp_c_set_option_int(solver, "max_iter", 1); } }

    template <bool slope> static int cost(double scale, const double* x, const double*, const double*, double* out, const FatropOcpCDims* s, void* me) {
        Inside& in = of(me);
        in.look();
        double sum = 0;
        for (int k = 0; k < K; ++k) {
            double one; const double* arg[] = {x + s->ux_offs[k], in.row[k].data(), &scale};
            double* res[] = {slope ? out + s->ux_offs[k] : &one};
            (slope ? kind(k).gradient : kind(k).cost)(arg, res, nullptr, nullptr, 0);
            if (!slope) sum += one;
        }
        if (!slope) *out = sum;
        return 1;
    }
    static int limits(const double* x, const double*, const double*, double* out, const FatropOcpCDims* s, void* me) {
        Inside& in = of(me);
        in.look();
        for (int i = 0; i < NX; ++i) out[s->g_offs[0] + i] = x[s->nu[0] + i] - in.start[i];
        for (int k = 0; k < K; ++k) {
            const double* arg[] = {x + s->ux_offs[k], in.row[k].data()};
            double none[NX]; double* res[] = {k + 1 < K ? out + s->dyn_eq_offs[k] : none, out + s->g_ineq_offs[k]};
            kind(k).limits(arg, res, nullptr, nullptr, 0);
            if (k + 1 < K) for (int j = 0; j < NX; ++j) res[0][j] -= x[s->ux_offs[k + 1] + s->nu[k + 1] + j];
        }
        return 1;
    }
    static int slopes(const double* x, const double*, const double*, blasfeo_dmat* ab, blasfeo_dmat* eq, blasfeo_dmat* ineq, const FatropOcpCDims* s, void* me) {
        Inside& in = of(me);
        in.look();
        const int n0 = NX + NU;
        blasfeo_dgese(n0 + 1, NX, 0, eq, 0, 0);
        for (int i = 0; i < NX; ++i) { BLASFEO_DMATEL(eq, NU + i, i) = 1; BLASFEO_DMATEL(eq, n0, i) = x[s->nu[0] + i] - in.start[i]; }
        for (int k = 0; k < K; ++k) {
            const int n = s->nx[k] + s->nu[k];
            double dyn[(NX + NU + 1) * NX], g[(NX + NU + 1) * kMostRows]; double* res[] = {dyn, g};
            const double* arg[] = {x + s->ux_offs[k], in.row[k].data()};
            kind(k).slopes(arg, res, nullptr, nullptr, 0);
            if (k + 1 < K) {
                for (int j = 0; j < NX; ++j) dyn[n + (n + 1) * j] -= x[s->ux_offs[k + 1] + s->nu[k + 1] + j];
                blasfeo_pack_dmat(n + 1, NX, dyn, n + 1, ab + k, 0, 0);
            }
            blasfeo_pack_dmat(n + 1, s->ng_ineq[k], g, n + 1, ineq + k, 0, 0);
        }
        return 1;
    }
    static int bends(double scale, const double* x, const double* lam, const double*, const double*, blasfeo_dmat* H, const FatropOcpCDims* s, void* me) {
        Inside& in = of(me);
        in.look();
        for (int k = 0; k < K; ++k) {
            const int n = s->nx[k] + s->nu[k];
            const double* arg[] = {x + s->ux_offs[k], in.row[k].data(), &scale, k + 1 < K ? lam + s->dyn_eq_offs[k] : nullptr, lam + s->g_ineq_offs[k]};
            double h[(NX + NU + 1) * (NX + NU)]; double* res[] = {h};
            kind(k).bends(arg, res, nullptr, nullptr, 0);
            if (!k) for (int i = 0; i < NX; ++i) h[n + (s->nu[0] + i) * (n + 1)] += lam[s->g_offs[0] + i];
            blasfeo_pack_dmat(n + 1, n, h, n + 1, H + k, 0, 0);
        }
        return 1;
    }

    Inside() {
        api.get_horizon_length = [](void*) { return K; };
        api.get_nx = [](int, void*) { return NX; };
        api.get_nu = [](int k, void*) { return kind(k).nu; };
        api.get_ng = [](int k, void*) { return k ? 0 : NX; };
        api.get_ng_ineq = [](int k, void*) { return kind(k).rows; };
        api.get_bounds = [](double* lo, double* hi, int k, void* me) { std::copy_n(of(me).lo[k].data(), kind(k).rows, lo); std::copy_n(of(me).hi[k].data(), kind(k).rows, hi); return 0; };
        api.get_initial_xk = [](double* x, int k, void* me) { std::copy_n(of(me).x[k].data(), NX, x); return 0; };
        api.get_initial_uk = [](double* u, int k, void* me) { std::copy_n(of(me).u[k].data(), kind(k).nu, u); return 0; };
        api.full_eval_obj = cost<false>;
        api.full_eval_obj_grad = cost<true>;
        api.full_eval_contr_viol = limits;
        api.full_eval_constr_jac = slopes;
        api.full_eval_lag_hess = bends;
        api.user_data = this;
        for (auto& r : lo) r.fill(-1);          // which sides are bounded must be known when it is made
        for (auto& r : hi) r.fill(1);
        solver = fatrop_ocp_c_create(&api, [](const char*, int) {}, []() {});
        if (!solver) return;
        fatrop_ocp_c_set_option_int(solver, "print_level", 0);
        fatrop_ocp_c_set_option_double(solver, "tol", 1e-4);
        fatrop_ocp_c_set_option_double(solver, "mu_init", 1e-2);
    }
};

Solver::Solver() : in_(new Inside) {}
Solver::~Solver() = default;
bool Solver::ready() const { return in_->solver != nullptr; }
int Solver::iterations() const { return in_->iterations; }
int Solver::status() const { return in_->status; }

Solver::Result Solver::improve(const State& s, int dir, const Bounds& most, const Room& room, const Passer* who, int passers, chair::Plan& plan) {
    Inside& in = *in_;
    in.iterations = 0; in.status = -1;
    if (!in.solver || plan.n_way < 2 * K - 1) return Result::none;
    const auto& way = plan.way;
    double length = 0;
    for (int i = 1; i < 2 * K - 1; ++i) length += std::hypot(way[i].x - way[i - 1].x, way[i].y - way[i - 1].y);
    if (length < 0.15) return Result::none;     // it is about to stand: nothing to smooth
    // all in the chair's own frame: small numbers
    const double c0 = std::cos(s.p.heading), s0 = std::sin(s.p.heading), sharp = 1 / num::turn_radius_min;
    const auto local = [&](double x, double y, double& a, double& b) { const double dx = x - s.p.x, dy = y - s.p.y; a = c0 * dx + s0 * dy; b = -s0 * dx + c0 * dy; };
    // the three persons who come nearest to the candidate
    std::array<int, CHAIR_PERSONS> near; near.fill(-1);
    std::array<double, CHAIR_PERSONS> far; far.fill(2.0);
    for (int i = 0; i < passers; ++i) {
        double least = 1e9;
        for (int k = 0; k < K; ++k) least = std::min(least, std::hypot(who[i].x + who[i].vx * k * kDt - way[2 * k].x, who[i].y + who[i].vy * k * kDt - way[2 * k].y) - who[i].r);
        for (int j = 0; j < CHAIR_PERSONS; ++j) if (least < far[j]) { for (int m = CHAIR_PERSONS - 1; m > j; --m) { far[m] = far[m - 1]; near[m] = near[m - 1]; } far[j] = least; near[j] = i; break; }
    }
    double was = 0, hard = num::decel_comfort;
    for (int k = 0; k + 1 < K; ++k) hard = std::max(hard, std::min(num::decel_sure, dir * (way[2 * k].v - way[2 * k + 2].v) / kDt + 0.02));
    const double front = num::hull_front, rear = -num::hull_rear, half = num::hull_side, d_front = front - half, d_rear = rear + half;
    for (int k = 0; k < K; ++k) {
        const chair::PlanPoint& p = way[2 * k];
        auto& x = in.x[k]; auto& r = in.row[k];
        local(p.x, p.y, x[0], x[1]);
        x[2] = was += chair::wrap(p.heading - s.p.heading - was);
        x[3] = p.v; x[4] = p.w;
        const double v = dir * double(p.v);
        r = {x[0], x[1], x[2], x[3], double(dir), sharp, kDt, front, rear, half, d_front, d_rear};
        int n = 0;
        const auto limit = [&](double lo, double hi) { in.lo[k][n] = lo; in.hi[k][n++] = hi; };
        if (k + 1 < K) {
            dir > 0 ? limit(-hard, num::accel_max) : limit(-num::accel_max, hard);
            limit(-num::turn_accel_max, num::turn_accel_max);
            in.u[k] = {std::min(in.hi[k][0], std::max(in.lo[k][0], double(way[2 * k + 2].v - p.v) / kDt)), std::min(num::turn_accel_max, std::max(-num::turn_accel_max, double(way[2 * k + 2].w - p.w) / kDt))};
        }
        if (!k) { in.start = {0, 0, 0, s.v, s.w}; x = in.start; continue; }
        const Room::Least left = room.hull({p.x, p.y, p.heading});
        double cap = most.v;
        if (left.edge < num::road_creep || left.thing < num::thing_creep) cap = std::min(cap, num::speed_creep);
        else if (!most.manoeuvre && (left.edge < num::road_slow || left.thing < num::thing_slow)) cap = std::min(cap, num::speed_slow);
        cap = std::max(cap, v) + 0.01;
        if (k == K - 1) cap = v + 0.02;         // from its end it can stop as the candidate can
        dir > 0 ? limit(-0.005, cap) : limit(-cap, 0.005);
        const double turn = std::max(num::turn_max, std::abs(x[4]) + 0.01), over = std::max(0.0, std::abs(x[4]) - v * sharp) + 0.01;
        limit(-turn, turn); limit(-over, kInf); limit(-over, kInf);
        // free ground: for each corner a half-plane that the candidate is in
        const double ch = std::cos(p.heading), sh = std::sin(p.heading);
        for (int i = 0; i < CHAIR_PLANES; ++i) {
            const double a = i < 2 ? front : rear, b = i % 2 ? -half : half, wx = p.x + a * ch - b * sh, wy = p.y + a * sh + b * ch;
            double gx, gy, lx, ly;
            const double room_ = room.slope(wx, wy, gx, gy), keep = std::min(kBand, room_ - 0.01);
            double* q = r.data() + 12 + 2 * i;
            local(wx, wy, lx, ly);
            if (room_ > 1.5 || (gx == 0 && gy == 0)) { q[0] = q[1] = 0; limit(-kInf, 1); continue; }
            q[0] = -(c0 * gx + s0 * gy); q[1] = -(-s0 * gx + c0 * gy);
            limit(-kInf, room_ - keep + q[0] * lx + q[1] * ly);
        }
        for (int i = 0; i < CHAIR_PERSONS; ++i) {
            double* q = r.data() + 12 + 2 * CHAIR_PLANES + 3 * i;
            q[0] = q[1] = 100; q[2] = 1;
            if (near[i] < 0) { limit(1, kInf); limit(1, kInf); continue; }
            const Passer& o = who[near[i]];
            const double px = o.x + o.vx * k * kDt, py = o.y + o.vy * k * kDt;
            local(px, py, q[0], q[1]);
            const double at[2] = {std::hypot(p.x + d_front * ch - px, p.y + d_front * sh - py), std::hypot(p.x + d_rear * ch - px, p.y + d_rear * sh - py)};
            const double ask = kDisc + o.r + num::person_slow + 0.05;
            q[2] = 1 / (ask * ask);
            for (double d : at) { const double keep = std::max(0.05, std::min(ask, d - 0.01)) / ask; limit(keep * keep, kInf); }
        }
    }
    in.looks = 0; in.late = false;
    fatrop_ocp_c_set_option_int(in.solver, "max_iter", kMostIterations);
    const int bad = fatrop_ocp_c_solve(in.solver);
    const auto* stats = fatrop_ocp_c_get_stats(in.solver);
    in.iterations = stats->iterations_count; in.status = stats->return_flag;
    if (in.late) return Result::late;
    if (bad) return Result::failed;
    // the points: its inputs driven again from where the chair is
    const auto* dims = fatrop_ocp_c_get_dims(in.solver);
    const double* z = fatrop_ocp_c_get_primal(in.solver)->pa;
    chair::Plan next = plan;
    std::array<double, NX> x = in.start;
    next.n_way = 2 * K - 1;
    for (int i = 0; i < 2 * K - 1; ++i) {
        if (i) { const double* u = z + dims->ux_offs[(i - 1) / 2]; move(x, u[0], u[1], kDt / 2); }
        double v = x[3];
        if (dir * v < 0) v = 0;
        next.way[i] = {way[i].t, float(s.p.x + c0 * x[0] - s0 * x[1]), float(s.p.y + s0 * x[0] + c0 * x[1]), float(chair::wrap(s.p.heading + x[2])), float(v), float(x[4])};
    }
    const chair::PlanPoint &a = next.way[2 * K - 2], &b = way[2 * K - 2];
    const double ahead = dir * ((a.x - b.x) * std::cos(b.heading) + (a.y - b.y) * std::sin(b.heading)), beside = std::abs(-(a.x - b.x) * std::sin(b.heading) + (a.y - b.y) * std::cos(b.heading));
    if (!(ahead < 0.15 && beside < 0.3) || dir * a.v > dir * b.v + 0.05) return Result::refused;           // not where the candidate can still stop
    if (!holds(s, next, dir, most, room, who, passers)) return Result::refused;
    plan = next;
    return Result::good;
}

}  // namespace planner
#endif
