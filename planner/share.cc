#include "planner/share.hh"

#include <algorithm>
#include <cmath>
#include <limits>

namespace planner {
namespace {
// The reference's numbers (share.py), its names. Choices, tried on made people, not measured on real ones.
constexpr double HORIZON = 5.0, SIDE = 1.4, FINE = 0.05, FAR_OFF = 3.0, SWINGS = 0.35, OTHERS = 0.45, RIGHT = 0.4, LONG = 0.35, SLOPE = 0.7;
constexpr int ASIDE = 3;
constexpr double SPREAD = 0.6, TIP = 0.08, SPARE = 0.12, BLOCKED = 60.0, W_ON = 0.3, TURN = 0.02;
constexpr double W_ROOM = 3.0, W_LATE = 3.0, W_BEND = 1.2, W_CHANGE = 0.1, W_RIGHT = 0.25;
constexpr double PACES[] = {1.0, 0.75, 0.5, 0.25, 0.0};
constexpr double UP = 0.6, DOWN = 0.9, NEAR = 0.8, TOUCH = 0.3, W_NEAR = 12.0, SEES = 9.0, PRIOR = 0.6, LEAST = 0.05;
constexpr double STEPS[] = {-0.9, -0.6, -0.3, 0.0, 0.3, 0.6, 0.9}, SLOWS[] = {1.0, 0.5};
constexpr double THEIR_STEP = 1.5, THEIR_SLOW = 4.0, OVER = 2.0, COMMIT = 12.0, SURE = 0.6, UNSURE = 0.15, LEARNS = 1.5, LATER = 4.0;
constexpr double AGREED = 0.5, STOOD = 0.15, SOON = 2.2, WALKS = 0.25;
constexpr double W_ASKED = 3.0;                 // ours: a second a metre on the side that the rules did not ask for
constexpr double kNever = 1e6, PI = chair::kPi;

double clip(double a, double lo, double hi) { return std::min(hi, std::max(lo, a)); }
double sq(double a) { return a * a; }

// m gone after t seconds from v to the speed `to`
double gone(double v, double to, double t) {
    const double a = to > v ? UP : DOWN, k = std::abs(to - v) / a;
    return t < k ? v * t + 0.5 * std::copysign(a, to - v) * t * t : 0.5 * (v + to) * k + to * (t - k);
}

// y at x between the points (xs, ys), xs not falling; outside the nearest end
template <class A, class B> double between(double x, const A& xs, const B& ys, int n) {
    if (x > xs[n - 1]) return ys[n - 1];
    if (x < xs[0]) return ys[0];
    int lo = 0, hi = n;                         // the last with xs <= x
    while (hi - lo > 1) { const int m = (lo + hi) / 2; (xs[m] <= x ? lo : hi) = m; }
    if (lo == n - 1 || xs[lo] == x) return ys[lo];
    return (ys[lo + 1] - ys[lo]) / (xs[lo + 1] - xs[lo]) * (x - xs[lo]) + ys[lo];
}
}  // namespace

Share::Share(double half, double front, double rear) : half_(half), long_(std::max(LONG, (front + rear) / 2 - half)), tip_((front + rear) / 2) {}

void Share::forget() { n_people_ = n_guess_ = 0; has_last_ = false; }

double Share::gives(int mover) const {
    for (int i = 0; i < n_people_; ++i) if (people_[i].mover == mover) return people_[i].gives;
    return -1;
}

void Share::on_line(double s, double& x, double& y, double& nx, double& ny) const {
    if (s <= 0) { x = px_[0]; y = py_[0]; nx = nx_[0]; ny = ny_[0]; return; }
    const double k = s / 0.25;
    const int i = int(k);
    if (i >= np_ - 1) { x = px_[np_ - 1]; y = py_[np_ - 1]; nx = nx_[np_ - 1]; ny = ny_[np_ - 1]; return; }
    const double f = k - i;
    x = px_[i] + f * (px_[i + 1] - px_[i]); y = py_[i] + f * (py_[i + 1] - py_[i]);
    nx = nx_[i] + f * (nx_[i + 1] - nx_[i]); ny = ny_[i] + f * (ny_[i + 1] - ny_[i]);
}

// Where everybody was measured now, and what that says of them.
void Share::met(const Mover* m, int movers, double dt) {
    std::swap(people_, before_);
    const int old = n_people_;
    std::array<bool, kMost> used{};
    n_people_ = 0;
    for (int i = 0; i < movers && n_people_ < kMost; ++i) {
        int best = -1;
        double least = std::numeric_limits<double>::infinity();
        for (int k = 0; k < old; ++k) {
            const Someone& q = before_[k];
            if (used[k]) continue;
            if (m[i].id) { if (q.id == m[i].id) { best = k; least = 0; } continue; }
            const double d = std::hypot(q.x + q.vx * dt - m[i].x, q.y + q.vy * dt - m[i].y);
            if (d < least) { least = d; best = k; }
        }
        Someone& q = people_[n_people_++];
        if (best >= 0 && least < 0.5) {
            used[best] = true; q = before_[best]; q.mover = i; q.half = m[i].half;
            q.course.see(m[i].x, m[i].y, dt);
            if (m[i].motions) q.course.believe(*m[i].motions);
            double at[4];
            q.course.at(at);
            q.x = at[0]; q.y = at[1]; q.vx = at[2]; q.vy = at[3];
            const double bx = q.course.bx, by = q.course.by, fast = std::hypot(bx, by);
            Course::Motion how;
            const double changed = q.course.aside(how);
            if (q.told && fast > WALKS && q.soon) {
                const double ux = bx / fast, uy = by / fast;
                const double aside = std::abs(ux * q.vy - uy * q.vx), slower = std::max(0.0, fast - (ux * q.vx + uy * q.vy));
                const double a = std::abs(q.told_a), s = q.told_s * (aside < 0.2);
                if (a > 0.1 || s > 0.1 || aside > 0.2) {        // they were expected to do something that one can see, or do it
                    const double less = sq(std::max(0.0, a - aside)) + sq(std::max(0.0, s - slower));
                    const double says = (sq(aside) + sq(s > 0.1 ? slower : 0.0) - less) / sq(UNSURE);
                    const double p = 1 / (1 + (1 - q.gives) / q.gives * std::exp(-dt * clip(says, -LEARNS, LEARNS)));
                    q.gives = clip(p, LEAST, 1 - LEAST);
                }
                if (how != Course::on && changed > SURE)        // they have left their way; not at once: one bad measurement is no step
                    q.gives += std::max(0.0, std::min(1 - LEAST, changed) - q.gives) * std::min(1.0, dt / 0.4);
            }
            continue;
        }
        q = Someone{};
        q.course.begin(m[i].x, m[i].y, m[i].vx, m[i].vy, m[i].wheels);
        if (m[i].motions) q.course.believe(*m[i].motions);
        q.x = m[i].x; q.y = m[i].y; q.vx = m[i].vx; q.vy = m[i].vy; q.half = m[i].half; q.wide = m[i].wheels ? OTHERS : 0.0;
        q.gives = PRIOR; q.mover = i; q.id = m[i].id;
    }
}

// What a second costs beside a person: nothing from NEAR on.
double Share::beside(double wx, double wy, double half) const {
    const double d2 = wx * wx + wy * wy, r = half_ + half + 0.1;
    if (d2 >= sq(NEAR + r)) return 0;
    const double far = std::sqrt(d2) - r;
    return W_NEAR * sq(clip((NEAR - far) / NEAR, 0, 1)) + BLOCKED * sq(clip((TOUCH - far) / TOUCH, 0, 1.5));
}
double Share::beside(double wx, double wy, const Someone& q, double ux, double uy) const {
    const double ahead = wx * ux + wy * uy, aside = wx * uy - wy * ux;
    double c = 0, i = 0;
    if (q.wide > 0) {
        const double bx = q.course.bx, by = q.course.by, n = std::max(1e-6, std::hypot(bx, by));
        c = q.wide * std::abs(ux * bx + uy * by) / n; i = q.wide * std::abs(ux * by - uy * bx) / n;
    }
    const double a = std::max(std::abs(ahead) - long_ - c, 0.0), b = std::max(std::abs(aside) - i, 0.0), r = half_ + q.half, d2 = a * a + b * b;
    if (d2 >= sq(NEAR + r)) return 0;
    const double far = std::sqrt(d2) - r;
    return W_NEAR * sq(clip((NEAR - far) / NEAR, 0, 1)) + BLOCKED * sq(clip((TOUCH - far) / TOUCH, 0, 1.5));
}

// What a person does now, and the move that is best for them against the chair's plan as they can see it.
void Share::guess(Someone& q, const Path& mine, const Field& field, Guess& g) {
    const double fast = std::hypot(q.vx, q.vy), n = std::hypot(q.course.bx, q.course.by);
    const bool walks = n > WALKS;
    const double lx = walks ? -q.course.by / n : 0, ly = walks ? q.course.bx / n : 0;
    Course::Motion how;
    const double changed = q.course.aside(how);
    Path on;
    q.course.way(changed > SURE ? how : Course::on, on);
    double least = std::numeric_limits<double>::infinity(), told_a = 0, told_s = 0;
    for (int f = 0; f < (fast > WALKS ? 2 : 1); ++f)
        for (int a = walks ? 0 : 3; a < (walks ? 7 : 4); ++a) {
            const double step = STEPS[a], keep = SLOWS[f];
            double cost = THEIR_STEP * step * step + RIGHT * std::max(step, 0.0) + THEIR_SLOW * (1 - keep) * 2, near = 0, tight = 0;
            Path at;
            for (int k = 0; k < kTicks; ++k) {
                const double part = step * std::min(k * kTick / OVER, 1.0);
                at.x[k] = on.x[0] + (on.x[k] - on.x[0]) * keep + lx * part; at.y[k] = on.y[0] + (on.y[k] - on.y[0]) * keep + ly * part;
                double room;
                field.row(at.x[k], at.y[k], 0, 0, 1, &room);
                tight += clip(0.25 - room, 0, 0.25) * 4 * 20 * kTick;
                near += beside(at.x[k] - mine.x[k], at.y[k] - mine.y[k], q.half);
            }
            cost = cost + tight + near * kTick;
            if (step == 0 && f == 0) g.keeps = at;
            if (cost < least) { least = cost; g.replies = at; told_a = step / OVER; told_s = fast * (1 - keep); }
        }
    q.told = true; q.told_a = told_a; q.told_s = told_s;
    double apart = std::numeric_limits<double>::infinity();
    for (int k = 0; k < kTicks && k * kTick <= SOON; ++k) apart = std::min(apart, std::hypot(g.keeps.x[k] - mine.x[k], g.keeps.y[k] - mine.y[k]));
    q.soon = apart < 1.5;
    g.q = &q;
}

// What a second at (x, y) at tick k costs because of this person.
double Share::part_of(const Guess& g, int k, double x, double y, double ux, double uy, double nx, double ny, double still) const {
    const double wx = x - g.keeps.x[k], wy = y - g.keeps.y[k], gives = g.q->gives;
    const bool later = k * kTick > still;
    double c = beside(wx, wy, *g.q, ux, uy);
    c = later ? (1 - gives) * std::min(c, LATER) : std::max(0.8, 1 - gives) * c;                // the belief buys time, never nearness
    c += gives * beside(x - g.replies.x[k], y - g.replies.y[k], *g.q, ux, uy);
    if (g.q->side && g.q->wide > 0 && std::abs(wx * ux + wy * uy) < 1.0 && (wx * nx + wy * ny) * g.q->side < 0.0) c += COMMIT;      // the side it has shown them
    return c;
}

// What it costs when nobody gives way after all, and the chair goes on with this plan for AGREED s and then stops.
double Share::way_out(const Row& was, const Row& aside, double v, double to) const {
    if (!n_guess_) return 0;
    const double then = std::min(std::max(to, v - DOWN * AGREED), v + UP * AGREED);
    double sum = 0;
    for (int k = 0; k < kTicks && k * kTick <= 2.5; ++k) {
        const double t = k * kTick, s = t < AGREED ? was[k] : was[2] + gone(then, 0.0, std::max(t - AGREED, 0.0));
        double x, y, nx, ny;
        on_line(s, x, y, nx, ny);
        const double a = between(s, was, aside, kTicks);
        x += nx * a; y += ny * a;
        const double fast = t < AGREED ? then : std::max(0.0, then - DOWN * (t - AGREED)), part = clip(fast / 0.3, STOOD, 1.0);
        for (int i = 0; i < n_guess_; ++i) sum += part * beside(x - guess_[i].keeps.x[k], y - guess_[i].keeps.y[k], *guess_[i].q, ny, -nx);
    }
    return sum * kTick;
}

// The cheapest places aside over the times at the pace that gives the metres s.
void Share::way(const Row& s, int cells, double d0, int slant, const Field& field, double still, const Extra& extra, Found& out) {
    const int nd = 2 * cells + 1, layers = n_guess_ ? 2 : 1;
    const double spare = std::max(SPARE, extra.spare);
    for (int k = 0; k < kTicks; ++k) {
        double qx, qy, nx, ny, middle[kWide], tip[kWide];
        on_line(s[k], qx, qy, nx, ny);
        const double ux = ny, uy = -nx, x0 = qx - nx * FINE * cells, y0 = qy - ny * FINE * cells, ds = std::max(k ? s[k] - s[k - 1] : 0.0, 0.05);
        field.row(x0, y0, nx * FINE, ny * FINE, nd, middle);
        for (int j = 0; j < nd; ++j) middle[j] -= half_;
        for (int a = 0; a < kSlants; ++a) {     // the room of the middle's circle, and of the two front corners: in a turn they swing out
            const double tan = clip((a - ASIDE) * FINE / ds, -SLOPE, SLOPE), n = std::sqrt(1 + tan * tan);
            const double ax = (ux + tan * nx) / n, ay = (uy + tan * ny) / n;
            double* room = room_[k][a];
            std::copy(middle, middle + nd, room);
            for (double side : {-half_, half_}) {
                field.row(x0 + ax * tip_ - ay * side, y0 + ay * tip_ + ax * side, nx * FINE, ny * FINE, nd, tip);
                for (int j = 0; j < nd; ++j) room[j] = std::min(room[j], tip[j]);
            }
        }
        for (int j = 0; j < nd; ++j) {
            const double d = FINE * (j - cells), x = x0 + nx * FINE * j, y = y0 + ny * FINE * j;
            double c = W_RIGHT * std::max(d, 0.0) + W_ON * d * d;
            if (extra.side) c += W_ASKED * std::max(0.0, -extra.side * d);
            if (has_last_) c += W_CHANGE * std::abs(d - between(s[k], last_s_, last_a_, kTicks));
            cost_[layers - 1][k][j] = c * kTick;                // with nobody there
            if (n_guess_) {
                double p = 0;
                for (int i = 0; i < n_guess_; ++i) p += part_of(guess_[i], k, x, y, ux, uy, nx, ny, still);
                cost_[0][k][j] = (c + p) * kTick;
            }
            // tight, for each slant, into room_'s place is not possible: room_ is asked again below
        }
    }
    // over the times, by the place and the slant: the chair turns first, and then gets aside
    for (int b = 0; b < layers; ++b) for (int a = 0; a < kSlants; ++a) for (int j = 0; j < nd; ++j)
        total_[b][a][j] = a == std::max(-ASIDE, std::min(ASIDE, slant)) + ASIDE && std::abs(FINE * (j - cells) - d0) <= FINE / 2 + 1e-9 ? 0.0 : kNever;
    for (int k = 1; k < kTicks; ++k) {
        const double ds = s[k] - s[k - 1];
        const int most = most_[k] = std::max(ds >= 0.05 ? 1 : 0, int(SLOPE * ds / FINE));        // slower, the same slant is less aside in a tick
        double middle[kWide], tight[kSlants][kWide];
        double qx, qy, nx, ny;
        on_line(s[k], qx, qy, nx, ny);
        field.row(qx - nx * FINE * cells, qy - ny * FINE * cells, nx * FINE, ny * FINE, nd, middle);
        for (int j = 0; j < nd; ++j) {
            const double m = middle[j] - half_, r = W_ROOM * sq(clip((SPREAD - m) / SPREAD, 0, 1));
            for (int a = 0; a < kSlants; ++a) tight[a][j] = (BLOCKED * sq(clip((spare - std::min(m, room_[k][a][j] + TIP)) / spare, 0, 3)) + r) * kTick;
        }
        for (int b = 0; b < layers; ++b) {
            for (int a = 0; a < kSlants; ++a) for (int j = 0; j < nd; ++j) next_[b][a][j] = kNever;
            for (int a = 0; a < kSlants; ++a) {
                const int m = std::max(-most, std::min(most, a - ASIDE));
                const double bend = W_BEND * sq(m * FINE) / std::max(ds, 0.05);
                const double* same = total_[b][a];
                const double* less = a ? total_[b][a - 1] : nullptr;
                const double* more = a + 1 < kSlants ? total_[b][a + 1] : nullptr;
                for (int j = std::max(0, m); j < nd + std::min(0, m); ++j) {
                    const int p = j - m;
                    double v = (less ? less[p] : kNever) + TURN;                // it slanted by one less, as much, one more
                    int8_t i = 0;
                    if (same[p] < v) { v = same[p]; i = 1; }
                    const double w = (more ? more[p] : kNever) + TURN;
                    if (w < v) { v = w; i = 2; }
                    came_[k][b][a][p] = i;
                    next_[b][a][j] = v + cost_[b][k][j] + tight[a][j] + bend;
                }
            }
        }
        std::swap(total_, next_);
    }
    std::array<int, kTicks> js{};
    for (int b = 0; b < layers; ++b) {
        int a = 0, j = 0;
        for (int i = 0; i < kSlants; ++i) for (int q = 0; q < nd; ++q) if (total_[b][i][q] < total_[b][a][j]) { a = i; j = q; }
        const double least = total_[b][a][j];
        double touch = -1;
        for (int k = kTicks - 1; k > 0; --k) {
            if (b == 0) js[k] = j;
            if (room_[k][a][j] < 0.0) touch = s[k] - s[0];
            j = std::max(0, std::min(nd - 1, j - std::max(-most_[k], std::min(most_[k], a - ASIDE))));
            a = std::max(0, std::min(kSlants - 1, a + came_[k][b][a][j] - 1));
        }
        if (b == 0) { js[0] = j; out.least = least; }
        if (b == layers - 1) { out.bare = least; out.touch = touch; }
    }
    for (int k = 0; k < kTicks; ++k) out.aside[k] = FINE * (js[k] - cells);
    double worst = 0;
    out.who = -1;
    for (int i = 0; i < n_guess_; ++i) {
        double c = 0;
        for (int k = 0; k < kTicks; ++k) {
            double qx, qy, nx, ny;
            on_line(s[k], qx, qy, nx, ny);
            c += part_of(guess_[i], k, qx + nx * out.aside[k], qy + ny * out.aside[k], ny, -nx, nx, ny, still);
        }
        if (c >= worst) { worst = c; out.who = i; }
    }
}

// The last plan's places, told along the new line.
void Share::take_over() {
    double low = 0;
    for (int k = 0; k < kTicks; ++k) {
        double best = std::numeric_limits<double>::infinity(), s = low, a = 0;
        for (int i = int(low / 0.25); i + 1 < np_; ++i) {
            const double ex = px_[i + 1] - px_[i], ey = py_[i + 1] - py_[i], wx = last_.x[k] - px_[i], wy = last_.y[k] - py_[i], n2 = ex * ex + ey * ey;
            const double t = clip((wx * ex + wy * ey) / n2, 0, 1), d = std::hypot(wx - t * ex, wy - t * ey);
            if (d < best) { best = d; s = (i + t) * 0.25; a = std::copysign(d, ex * wy - ey * wx); }
        }
        low = last_s_[k] = std::max(low, s);
        last_a_[k] = a;
    }
}

bool Share::plan(const Point* line, int n, double x, double y, double h, double v, double wish, const Field& field, const Mover* movers, int n_movers,
                 double dt, Out& out, const Extra& extra) {
    out.n = 0;
    if (n < 2 || n > kLine || !std::isfinite(x + y + h + v + wish) || v < 0 || wish < 0 || n_movers > kMost) return false;
    // the line in points 0.25 m apart, and straight on from its end: how far it may drive is not said here
    std::array<double, kLine> ls{}, lx{}, ly{};
    int m = 1;
    lx[0] = line[0].x; ly[0] = line[0].y;
    for (int i = 1; i < n; ++i) {
        const double d = std::hypot(line[i].x - line[i - 1].x, line[i].y - line[i - 1].y);
        if (!std::isfinite(d)) return false;
        if (d <= 1e-6) continue;
        ls[m] = ls[m - 1] + d; lx[m] = line[i].x; ly[m] = line[i].y; ++m;
    }
    const int own = int(std::ceil((ls[m - 1] + 1e-6) / 0.25 - 1e-12)), tail = 29;
    if (ls[m - 1] < 0.5 || own + tail > kLine) return false;
    for (int i = 0; i < own; ++i) { px_[i] = between(0.25 * i, ls, lx, m); py_[i] = between(0.25 * i, ls, ly, m); }
    double ux = px_[own - 1] - px_[own - 2], uy = py_[own - 1] - py_[own - 2];
    const double un = std::hypot(ux, uy);
    if (!(un > 1e-9)) return false;
    ux /= un; uy /= un;
    np_ = own + tail;
    for (int i = own; i < np_; ++i) { px_[i] = px_[own - 1] + ux * 0.25 * (i - own + 1); py_[i] = py_[own - 1] + uy * 0.25 * (i - own + 1); }
    {   // its left: the slope, smoothed over seven points
        std::array<double, kLine> gx{}, gy{};
        for (int i = 0; i < np_; ++i) {
            const int a = std::max(0, i - 1), b = std::min(np_ - 1, i + 1);
            gx[i] = (px_[b] - px_[a]) / (b - a); gy[i] = (py_[b] - py_[a]) / (b - a);
        }
        for (int i = 0; i < np_; ++i) {
            double a = 0, b = 0;
            for (int k = -3; k <= 3; ++k) { const int q = std::max(0, std::min(np_ - 1, i + k)); a += gx[q]; b += gy[q]; }
            const double c = std::hypot(a, b);
            if (!(c > 1e-9)) return false;      // it turns back on itself
            nx_[i] = -b / c; ny_[i] = a / c;
        }
    }
    met(movers, n_movers, dt);
    if (extra.moved && has_last_) take_over();
    int k0 = 0;
    double least = std::numeric_limits<double>::infinity();
    for (int i = 0; i < np_; ++i) { const double d = std::hypot(px_[i] - x, py_[i] - y); if (d < least) { least = d; k0 = i; } }
    const double n0x = nx_[k0], n0y = ny_[k0], s0 = 0.25 * k0;
    const double d0 = clip((x - px_[k0]) * n0x + (y - py_[k0]) * n0y, -FAR_OFF, FAR_OFF);
    const int cells = std::min((kWide - 1) / 2, int(std::ceil(std::max(SIDE, std::abs(d0) + SWINGS) / FINE - 1e-6)));      // to where the chair is, and where it swings out to
    const double slope = std::tan(clip(std::remainder(h - std::atan2(-n0x, n0y), 2 * PI), -0.9, 0.9));
    Path mine;
    for (int k = 0; k < kTicks; ++k) {          // where a person takes the chair to be: along its last plan, and before there was one straight on
        const double s = s0 + gone(v, std::max(v, 0.5 * wish), k * kTick), a = has_last_ ? between(s, last_s_, last_a_, kTicks) : d0;
        double nx, ny;
        on_line(s, mine.x[k], mine.y[k], nx, ny);
        mine.x[k] += nx * a; mine.y[k] += ny * a;
    }
    n_guess_ = 0;
    for (int i = 0; i < n_people_; ++i) {
        Someone& q = people_[i];
        if (std::hypot(q.x - x, q.y - y) >= SEES) continue;
        guess(q, mine, field, guess_[n_guess_++]);
        const double bn = std::hypot(q.course.bx, q.course.by);
        if (bn > WALKS && q.course.bx * n0y - q.course.by * n0x < -0.7 * bn && !q.side) q.side = -1;     // comes towards it: both keep to the right
    }
    double best = std::numeric_limits<double>::infinity();
    Found found, take;
    Row s{}, chosen{};
    for (int i = 0; i < (n_guess_ ? 5 : 1); ++i) {
        const double f = PACES[i], to = f * wish;
        for (int k = 0; k < kTicks; ++k) s[k] = s0 + gone(v, to, k * kTick);
        way(s, cells, d0, int(std::nearbyint(slope * v * kTick / FINE)), field, v / DOWN + 0.5, extra, found);
        double total = found.least + W_LATE * (gone(v, wish, HORIZON) - (s[kTicks - 1] - s0));
        total -= found.bare;                    // only what people cost chooses the pace: a narrow place ahead is no reason to stand
        total += way_out(s, found.aside, v, to);
        if (has_last_ && n_guess_) total += 0.3 * std::abs(f - last_f_);        // it does not waver between two that are alike
        if (total < best) { best = total; take = found; chosen = s; out.factor = f; }
    }
    if (!std::isfinite(best)) return false;
    Path path;
    std::array<double, kTicks> nx{}, ny{};
    for (int k = 0; k < kTicks; ++k) {
        on_line(chosen[k], path.x[k], path.y[k], nx[k], ny[k]);
        path.x[k] += nx[k] * take.aside[k]; path.y[k] += ny[k] * take.aside[k];
    }
    for (int g = 0; g < n_guess_; ++g) {        // who comes towards it is met on the right, unless the plan had to choose the left
        Someone& q = *guess_[g].q;
        int i = 0;
        double near = std::numeric_limits<double>::infinity();
        for (int k = 0; k < kTicks; ++k) { const double d = std::hypot(path.x[k] - guess_[g].keeps.x[k], path.y[k] - guess_[g].keeps.y[k]); if (d < near) { near = d; i = k; } }
        const double bx = q.course.bx, by = q.course.by, bn = std::hypot(bx, by);
        const double off = (path.x[i] - guess_[g].keeps.x[i]) * nx[i] + (path.y[i] - guess_[g].keeps.y[i]) * ny[i];
        if (bn < WALKS || bx * ny[i] - by * nx[i] > -0.5 * bn) q.side = 0;
        else if (std::abs(off) > 0.3) q.side = off > 0 ? 1 : -1;
    }
    last_ = path; last_s_ = chosen; last_a_ = take.aside; last_f_ = out.factor; has_last_ = true;
    out.way[out.n++] = {path.x[0], path.y[0]};
    for (int k = 1; k < kTicks; ++k)
        if (std::hypot(path.x[k] - out.way[out.n - 1].x, path.y[k] - out.way[out.n - 1].y) > 0.05) out.way[out.n++] = {path.x[k], path.y[k]};
    for (int i = 0; i < np_; ++i)               // behind what is planned: on along the line, still as far aside
        if (0.25 * i > chosen[kTicks - 1] + 0.5) out.way[out.n++] = {px_[i] + nx_[i] * take.aside[kTicks - 1], py_[i] + ny_[i] * take.aside[kTicks - 1]};
    out.pace = out.factor * wish;
    out.touch = take.touch;
    out.person = out.factor < 1.0 && take.who >= 0 ? guess_[take.who].q->mover : -1;
    return true;
}

}  // namespace planner
