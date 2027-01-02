#include "planner/course.hh"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace planner {
namespace {
constexpr double STEP = 0.5;                    // m/s across, of one who steps aside
constexpr double BEND = 0.5, LEAN = 0.35;       // rad/s of one on wheels that turns; rad off their way that shows it
constexpr double WALKS = 0.25;                  // m/s: slower, they stand, and have no left and right
constexpr double STAY = 1.2;                    // s a motion lasts, about
constexpr double TAKES = 0.35;                  // s in which a speed is reached
constexpr double SEEN = 0.07;                   // m: how exactly a place is measured
constexpr double JERK = 0.5;                    // m/s2 the speed may waver
constexpr double SLOWLY = 1.5;                  // s over which the way they are on is learned
constexpr double OVER = 0.9;                    // m a step aside goes, at most
}  // namespace

void Course::begin(double x, double y, double vx, double vy, bool wheels) {
    wheels_ = wheels; age_ = 0; bx = vx; by = vy;
    std::memset(p_, 0, sizeof p_);
    for (int m = 0; m < 4; ++m) {
        x_[m][0] = x; x_[m][1] = y; x_[m][2] = vx; x_[m][3] = vy;
        p_[m][0][0] = p_[m][1][1] = SEEN * SEEN; p_[m][2][2] = p_[m][3][3] = 0.3;
        mu_[m] = m ? 0.05 : 0.85;
    }
}

void Course::believe(const std::array<float, 4>& p) {
    double sum = 0;
    for (float a : p) { if (!(a >= 0.0f) || !std::isfinite(a)) return; sum += a; }
    if (sum < 1e-3) return;
    for (int m = 0; m < 4; ++m) mu_[m] = std::max(1e-6, p[m] / sum);
}

void Course::at(double out[4]) const {
    for (int k = 0; k < 4; ++k) { out[k] = 0; for (int m = 0; m < 4; ++m) out[k] += mu_[m] * x_[m][k]; }
}

void Course::to(double out[4][2]) const {
    const double n = std::hypot(bx, by);
    for (int m = 0; m < 3; ++m) { out[m][0] = bx; out[m][1] = by; }
    out[3][0] = out[3][1] = 0;
    if (n < WALKS) return;
    double ax = -by / n, ay = bx / n;
    if (wheels_) {
        const double c = std::cos(LEAN);
        ax *= std::sin(LEAN) * n; ay *= std::sin(LEAN) * n;
        out[1][0] = c * bx + ax; out[1][1] = c * by + ay; out[2][0] = c * bx - ax; out[2][1] = c * by - ay;
        return;
    }
    out[1][0] = bx + STEP * ax; out[1][1] = by + STEP * ay; out[2][0] = bx - STEP * ax; out[2][1] = by - STEP * ay;
}

void Course::see(double x, double y, double dt) {
    if (!(dt > 0)) return;
    const double leave = 1 - std::exp(-dt / STAY);
    double go[4][4], c[4] = {}, w[4][4];
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j)
        go[i][j] = i == j ? 1 - leave : i == 0 ? leave / 3 : j == 0 ? leave * 2 / 3 : leave / 6;
    for (int j = 0; j < 4; ++j) for (int i = 0; i < 4; ++i) c[j] += mu_[i] * go[i][j];
    for (int i = 0; i < 4; ++i) for (int j = 0; j < 4; ++j) w[i][j] = mu_[i] * go[i][j] / c[j];
    const double k = 1 - std::exp(-dt / TAKES), f = dt * (1 - k / 2), q = JERK * JERK * dt;
    double goal[4][2], nx[4][4], np[4][4][4], like[4], sum = 0;
    to(goal);
    for (int j = 0; j < 4; ++j) {
        double a[4] = {}, p[4][4] = {};
        for (int i = 0; i < 4; ++i) for (int r = 0; r < 4; ++r) a[r] += w[i][j] * x_[i][r];
        for (int i = 0; i < 4; ++i) for (int r = 0; r < 4; ++r) for (int s = 0; s < 4; ++s)
            p[r][s] += w[i][j] * (p_[i][r][s] + (x_[i][r] - a[r]) * (x_[i][s] - a[s]));
        const double b[4] = {a[0] + f * a[2] + goal[j][0] * dt * k / 2, a[1] + f * a[3] + goal[j][1] * dt * k / 2,
                             (1 - k) * a[2] + goal[j][0] * k, (1 - k) * a[3] + goal[j][1] * k};
        double fp[4][4], n[4][4];               // F P, then F P F'
        for (int s = 0; s < 4; ++s) {
            fp[0][s] = p[0][s] + f * p[2][s]; fp[1][s] = p[1][s] + f * p[3][s];
            fp[2][s] = (1 - k) * p[2][s]; fp[3][s] = (1 - k) * p[3][s];
        }
        for (int r = 0; r < 4; ++r) {
            n[r][0] = fp[r][0] + f * fp[r][2]; n[r][1] = fp[r][1] + f * fp[r][3];
            n[r][2] = (1 - k) * fp[r][2]; n[r][3] = (1 - k) * fp[r][3];
        }
        n[0][0] += q * dt * dt / 3; n[1][1] += q * dt * dt / 3; n[2][2] += q; n[3][3] += q;
        const double zx = x - b[0], zy = y - b[1];
        const double s00 = n[0][0] + SEEN * SEEN, s01 = n[0][1], s10 = n[1][0], s11 = n[1][1] + SEEN * SEEN, det = s00 * s11 - s01 * s10;
        const double i00 = s11 / det, i01 = -s01 / det, i10 = -s10 / det, i11 = s00 / det;
        for (int r = 0; r < 4; ++r) {
            const double g0 = n[r][0] * i00 + n[r][1] * i10, g1 = n[r][0] * i01 + n[r][1] * i11;
            nx[j][r] = b[r] + g0 * zx + g1 * zy;
            for (int s = 0; s < 4; ++s) np[j][r][s] = n[r][s] - g0 * n[0][s] - g1 * n[1][s];
        }
        like[j] = std::exp(-0.5 * (zx * (i00 * zx + i01 * zy) + zy * (i10 * zx + i11 * zy))) / std::sqrt(det) + 1e-12;
    }
    std::memcpy(x_, nx, sizeof x_); std::memcpy(p_, np, sizeof p_);
    for (int m = 0; m < 4; ++m) { mu_[m] = std::max(c[m] * like[m], 1e-6); sum += mu_[m]; }
    for (double& m : mu_) m /= sum;
    age_ += dt;
    double now[4];
    at(now);
    if (age_ < 0.8) {                           // new: whatever it is, it is their way
        const double a = std::min(1.0, dt / 0.4);
        bx += a * (now[2] - bx); by += a * (now[3] - by);
    } else {                                    // one on wheels that has turned goes on in the new direction
        const double* to_ = wheels_ ? now : x_[0];
        const double a = std::min(1.0, dt / SLOWLY) * (wheels_ ? std::max(mu_[0], 0.4) : mu_[0]);
        bx += a * (to_[2] - bx); by += a * (to_[3] - by);
    }
}

double Course::aside(Motion& m) const {
    int k = 0;
    for (int i = 1; i < 4; ++i) if (mu_[i] > mu_[k]) k = i;
    m = Motion(k);
    return k ? mu_[k] : 1 - mu_[0];
}

void Course::way(Motion m, Path& out) const {
    double now[4], goal[4][2];
    at(now); to(goal);
    const double n = std::hypot(bx, by);
    if ((m == left || m == right) && n > WALKS) {
        const int e = m == left ? 1 : -1;
        if (wheels_) {                          // an arc of up to 45 degrees, and on
            const double a0 = std::atan2(now[3], now[2]), fast = std::hypot(now[2], now[3]);
            double x = now[0], y = now[1], cx = std::cos(a0) * fast, cy = std::sin(a0) * fast;
            out.x[0] = x; out.y[0] = y;
            for (int i = 1; i < kTicks; ++i) {
                const double a = a0 + e * std::min(BEND * i * kTick, 3.14159265358979323846 / 4), dx = std::cos(a) * fast, dy = std::sin(a) * fast;
                x += (dx + cx) / 2 * kTick; y += (dy + cy) / 2 * kTick; cx = dx; cy = dy;
                out.x[i] = x; out.y[i] = y;
            }
            return;
        }
        for (int i = 0; i < kTicks; ++i) {
            const double t = i * kTick, a = e * std::min(STEP * t, OVER);
            out.x[i] = now[0] + bx * t - by / n * a; out.y[i] = now[1] + by * t + bx / n * a;
        }
        return;
    }
    for (int i = 0; i < kTicks; ++i) {
        const double t = i * kTick, k = TAKES * (1 - std::exp(-t / TAKES));
        out.x[i] = now[0] + goal[m][0] * t + (now[2] - goal[m][0]) * k; out.y[i] = now[1] + goal[m][1] * t + (now[3] - goal[m][1]) * k;
    }
}

}  // namespace planner
