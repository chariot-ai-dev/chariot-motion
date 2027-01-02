#include "planner/route.hh"

#include <algorithm>
#include <cmath>

#include "chair/numbers.hh"

namespace planner {
namespace num = chair::num;
namespace {
constexpr double kHalf = num::hull_side;
constexpr double kWell = kHalf + 0.20;          // m from the middle: with so much room straight on is good
constexpr double kLeast = kHalf + 0.03;         // with less it does not go through
}  // namespace

bool Route::free(const Room& room, double x0, double y0, double x1, double y1, double need) const {
    const double d = std::hypot(x1 - x0, y1 - y0);
    const int n = std::max(1, int(std::ceil(d / 0.1)));
    for (int i = 0; i <= n; ++i) {
        const double x = x0 + (x1 - x0) * i / n, y = y0 + (y1 - y0) * i / n;
        if (i * d / n > 0.6 && room.known(x, y) < need) return false;           // where it stands now it stands
    }
    return true;
}

bool Route::around(const Room& room, double x, double y, double gx, double gy) {
    const int mid = kSide / 2;
    const auto px = [&](int i) { return x + (i % kSide - mid) * kStep; };
    const auto py = [&](int i) { return y + (i / kSide - mid) * kStep; };
    cost_.fill(1e9f); extra_.fill(-1.0f);
    const auto extra = [&](int i) {             // what a metre there costs; 1e9: not through there
        if (extra_[i] >= 0) return extra_[i];
        const double a = px(i), b = py(i), r = room.known(a, b), near = std::hypot(a - x, b - y);
        double c = 1e9;
        if (r >= kLeast || (near < 0.5 && r > 0)) {
            const double want = kHalf + 0.5;
            c = 1 + 4 * std::pow(std::max(0.0, want - r) / want, 2) * 4 + (room.seen(a, b) ? 0.0 : 3.0);
            for (int k = 1; k < last_.n; k += 2) if (std::hypot(last_.p[k][0] - a, last_.p[k][1] - b) < 0.35) { c *= 0.85; break; }
        }
        return extra_[i] = float(c);
    };
    const auto guess = [&](int i) { return 0.85 * std::hypot(px(i) - gx, py(i) - gy); };
    const auto later = [](const Item& a, const Item& b) { return a.f > b.f; };
    size_t n = 0;
    const int start = mid * kSide + mid;
    cost_[start] = 0; from_[start] = -1;
    heap_[n++] = {float(guess(start)), start};
    int best = start; double nearest = guess(start);
    while (n) {
        std::pop_heap(heap_.begin(), heap_.begin() + n, later);
        const Item q = heap_[--n];
        const double h = guess(q.at);
        if (q.f > cost_[q.at] + h + 1e-4) continue;
        if (h < nearest) { nearest = h; best = q.at; }
        if (h < 0.85 * 0.15) break;
        const int i0 = q.at % kSide, j0 = q.at / kSide;
        for (int dj = -1; dj <= 1; ++dj) for (int di = -1; di <= 1; ++di) {
            const int i = i0 + di, j = j0 + dj, to = j * kSide + i;
            if ((!di && !dj) || i < 0 || j < 0 || i >= kSide || j >= kSide) continue;
            const float e = extra(to);
            if (e > 1e8f) continue;
            const float c = cost_[q.at] + float(kStep * (di && dj ? 1.41421356 : 1.0)) * e;
            if (c >= cost_[to] - 1e-5f || n >= heap_.size()) continue;
            cost_[to] = c; from_[to] = q.at;
            heap_[n++] = {float(c + guess(to)), to};
            std::push_heap(heap_.begin(), heap_.begin() + n, later);
        }
    }
    if (best == start) return false;
    std::array<std::array<double, 2>, 300> back;
    int m = 0;
    for (int i = best; i >= 0 && m < 300; i = from_[i]) back[m++] = {px(i), py(i)};
    std::reverse(back.begin(), back.begin() + m);
    last_.n = 0; last_.whole = nearest < 0.85 * 0.3;
    if (last_.whole && m > 1) back[m - 1] = {gx, gy};
    // corners cut where there is as much room, then points every 0.25 m, then softened
    std::array<std::array<double, 2>, 64> bent; int b = 0;
    bent[b++] = back[0];
    for (int i = 0; i < m - 1 && b < 64;) {
        int j = m - 1;
        for (; j > i + 1; --j) {
            double least = kWell;
            for (int k = i; k <= j; ++k) if (k) least = std::min(least, room.known(back[k][0], back[k][1]));
            if (free(room, back[i][0], back[i][1], back[j][0], back[j][1], std::max(kLeast, least - 0.03))) break;
        }
        i = j; bent[b++] = back[i];
    }
    std::array<std::array<double, 2>, kMost> line; int l = 0;
    for (int i = 0; i + 1 < b; ++i) {
        const double d = std::hypot(bent[i + 1][0] - bent[i][0], bent[i + 1][1] - bent[i][1]);
        const int k = std::max(1, int(std::ceil(d / 0.25)));
        for (int q = i ? 1 : 0; q <= k && l < kMost; ++q) line[l++] = {bent[i][0] + (bent[i + 1][0] - bent[i][0]) * q / k, bent[i][1] + (bent[i + 1][1] - bent[i][1]) * q / k};
    }
    for (int i = 0; i < l; ++i) {
        const int w = std::min(2, std::min(i, l - 1 - i));
        double a = 0, c = 0;
        for (int k = -w; k <= w; ++k) { a += line[i + k][0]; c += line[i + k][1]; }
        last_.p[i][0] = a / (2 * w + 1); last_.p[i][1] = c / (2 * w + 1);
    }
    last_.n = l;
    return l > 1;
}

bool Route::find(const Room& room, double x, double y, double heading, const chair::Pose2& to, Line& out) {
    double gx = to.x, gy = to.y;
    const double far = std::hypot(gx - x, gy - y);
    const bool whole = far <= kFar;
    if (!std::isfinite(far) || far < 1e-3) return false;
    if (!whole) { gx = x + (gx - x) * kFar / far; gy = y + (gy - y) * kFar / far; }
    bool kept = false;
    if (free(room, x, y, gx, gy, kWell)) {
        const int n = std::max(3, int(std::ceil(std::min(far, kFar) / 0.25)) + 1);
        last_.n = std::min(n, kMost);
        for (int i = 0; i < last_.n; ++i) { last_.p[i][0] = x + (gx - x) * i / (last_.n - 1); last_.p[i][1] = y + (gy - y) * i / (last_.n - 1); }
        last_.whole = whole;
    } else {
        if (last_.n > 2 && std::hypot(goal_.x - to.x, goal_.y - to.y) < 0.5 && whole == last_.whole) {
            int k = 0;
            for (int i = 1; i < last_.n; ++i) if (std::hypot(last_.p[i][0] - x, last_.p[i][1] - y) < std::hypot(last_.p[k][0] - x, last_.p[k][1] - y)) k = i;
            kept = last_.n - k > (whole ? 3 : 20) && std::hypot(last_.p[k][0] - x, last_.p[k][1] - y) < 0.8;
            for (int i = k; i + 1 < last_.n && kept; ++i) kept = free(room, last_.p[i][0], last_.p[i][1], last_.p[i + 1][0], last_.p[i + 1][1], kLeast) && room.known(last_.p[i + 1][0], last_.p[i + 1][1]) >= kLeast;
            if (kept && k) { for (int i = k; i < last_.n; ++i) { last_.p[i - k][0] = last_.p[i][0]; last_.p[i - k][1] = last_.p[i][1]; } last_.n -= k; }
        }
        if (!kept && !around(room, x, y, gx, gy)) { last_.n = 0; return false; }
    }
    goal_ = to;
    // it begins a metre behind the chair: begun at it, a plan in a bend starts beside it
    double ux = last_.p[1][0] - last_.p[0][0], uy = last_.p[1][1] - last_.p[0][1];
    const double u = std::hypot(ux, uy);
    if (!(u > 1e-9)) { ux = std::cos(heading); uy = std::sin(heading); } else { ux /= u; uy /= u; }
    out.n = 0; out.whole = last_.whole; out.moved = true;
    for (int i = 4; i > 0 && !kept; --i) { out.p[out.n][0] = last_.p[0][0] - 0.25 * i * ux; out.p[out.n++][1] = last_.p[0][1] - 0.25 * i * uy; }
    if (kept) { out.p[out.n][0] = last_.p[0][0] - ux; out.p[out.n++][1] = last_.p[0][1] - uy; }
    for (int i = 0; i < last_.n && out.n < kMost; ++i) { out.p[out.n][0] = last_.p[i][0]; out.p[out.n++][1] = last_.p[i][1]; }
    return out.n > 2;
}

}  // namespace planner
