#include "planner/manoeuvre.hh"

#include <algorithm>
#include <cmath>

#include "planner/reeds_shepp.hh"

namespace planner {
namespace num = chair::num;
namespace {
constexpr double kPi = chair::kPi, kMid = (num::hull_front - num::hull_rear) / 2;
constexpr double kRadius = 1.1 * num::turn_radius_min;         // the rest is to steer with
constexpr double kNear = 0.08, kAway = 0.6;      // m: the box begins no nearer to the outline; so far from its place it has left what was in the box there
struct Try { double edge, thing, step; };
// m to an edge and to a thing; the first that has a way is taken. Always with the driving box clear, or the last check refuses it
constexpr Try kTries[] = {{0.17, 0.17, 0.10}, {num::road_stop, kNear, 0.10}, {num::road_stop, kNear, 0.05}};
constexpr int kMostLooks[] = {40000, 60000, 60000};         // at the outline, for each: what finds a way finds it in a fraction of them
constexpr int kMostWays = 16;                    // of a shot, the cheapest
}  // namespace

struct Manoeuvre::Large {
    std::array<Node, kNodes> node;
    std::array<Item, kNodes> heap;
    std::array<uint64_t, kTable> key;           // 0: empty
    std::array<int, kTable> best;
};

Manoeuvre::Manoeuvre() : large_(new Large) {}
Manoeuvre::~Manoeuvre() = default;

bool Manoeuvre::free(const Room& room, double x, double y, double h, double& least) const {
    --left_; ++spent_;
    const Room::Least r = room.hull({x, y, h});
    if (r.edge < need_.edge || r.thing < need_.thing || !(to_pose_ ? r.slim : r.clear)) {
        // who begins with something in the box may leave it, and comes no nearer
        // but what the driving asks of this start it must keep, or the leg that is found is refused, and found again
        if (to_pose_ ? now_.still_slim && !r.still_slim : now_.still_clear && !r.still_clear) return false;
        if ((to_pose_ ? now_.slim : now_.clear) || std::hypot(x - start_.x, y - start_.y) > kAway || r.edge < std::min(need_.edge, now_.edge - 0.01) || r.thing < std::min(need_.thing, now_.thing - 0.01)) return false;
    }
    least = std::min(least, std::min(r.edge, r.thing + 0.05));
    return true;
}

double Manoeuvre::on(double x, double y, double h, double& beside, double& off) const {
    const double a = x + kMid * std::cos(h), b = y + kMid * std::sin(h);
    int k = 0; double best = 1e18;
    for (int i = 0; i < n_line_; ++i) {
        const double dx = line_[i][0] - a, dy = line_[i][1] - b, d = dx * dx + dy * dy;
        if (d < best) { best = d; k = i; }
    }
    beside = std::sqrt(best); off = std::abs(chair::wrap(h - line_[k][2]));
    return line_[k][3];
}

// Where the best cost of this place is kept: cells of half a step and one turn.
int* Manoeuvre::slot(double x, double y, double h) {
    const int64_t round = std::lround(2 * kPi / turn_), i = std::lround((x - a_.x) / (step_ / 2)) + 4096, j = std::lround((y - a_.y) / (step_ / 2)) + 4096;
    const uint64_t key = (uint64_t(i) << 40 | uint64_t(j & 0xfffff) << 16 | uint64_t((std::lround(chair::wrap(h) / turn_) + round) % round)) + 1;
    size_t at = size_t(key * 0x9E3779B97F4A7C15ull >> 45) % kTable;
    for (int n = 0; n < 64; ++n, at = (at + 1) % kTable) {
        if (large_->key[at] == key) return &large_->best[at];
        if (!large_->key[at]) { large_->key[at] = key; large_->best[at] = -1; return &large_->best[at]; }
    }
    return nullptr;                             // full: as if it had been there
}

void Manoeuvre::start_try(const Room& room) {
    const Try& t = kTries[try_];
    step_ = t.step; turn_ = 0.5 * step_ / kRadius;
    const Room::Least at = room.hull(a_);
    now_ = room.hull(start_);
    need_ = {std::min(t.edge, std::max(num::road_stop, at.edge - 1e-3)), std::min(t.thing, std::max(kNear, at.thing - 1e-3))};         // the place itself may be as near as that
    large_->key.fill(0);
    large_->node[0] = {float(a_.x), float(a_.y), float(a_.heading), 0, -1, 9};
    *slot(a_.x, a_.y, a_.heading) = 0;
    large_->heap[0] = {0, 0};
    n_nodes_ = n_heap_ = 1; looked_ = spent_ = 0;
    double beside, off;
    begin_ = to_pose_ || to_place_ ? 0 : on(a_.x, a_.y, a_.heading, beside, off);
    past_ = to_pose_ || to_place_ ? 0 : std::min(kPast, line_[n_line_ - 1][3] - begin_ - 0.1);           // the goal may be nearer
}

bool Manoeuvre::along(const Room& room, const chair::Pose2& start, const double (*line)[2], int n) {
    forget();
    to_pose_ = away_ = to_place_ = false; correct_ = kCorrects; back_ = 4; start_ = a_ = start; n_line_ = 0;
    double left = 0, gone = 0;
    for (int i = 0; i + 1 < n; ++i) {
        const double dx = line[i + 1][0] - line[i][0], dy = line[i + 1][1] - line[i][1], d = std::hypot(dx, dy);
        if (!(d > 1e-6)) continue;
        for (; left <= d && n_line_ < kLine; left += 0.1) line_[n_line_++] = {line[i][0] + dx * left / d, line[i][1] + dy * left / d, std::atan2(dy, dx), gone + left};
        left -= d; gone += d;
    }
    if (n_line_ < 10) return false;
    try_ = 0; looked_all_ = 0;
    start_try(room);
    state_ = State::runs;
    return true;
}

bool Manoeuvre::to(const Room& room, const chair::Pose2& start, double x, double y) {
    forget();
    to_pose_ = away_ = false; to_place_ = true; correct_ = kCorrects; back_ = 1.5; start_ = a_ = start; b_ = {x, y, 0}; try_ = 0; looked_all_ = 0;
    if (std::hypot(start.x - x, start.y - y) > 3.0) return false;
    start_try(room);
    state_ = State::runs;
    return true;
}

bool Manoeuvre::back(const chair::Pose2* been, int n) {
    forget();
    if (n < 2) return false;
    start_ = been[n - 1];
    for (int i = n - 2; i >= 0; --i) {
        const double ahead = (been[i].x - been[i + 1].x) * std::cos(been[i].heading) + (been[i].y - been[i + 1].y) * std::sin(been[i].heading);
        put(been[i], ahead > 0 ? 1 : -1);
    }
    state_ = State::found;
    return true;
}

bool Manoeuvre::into(const Room& room, const chair::Pose2& start, const chair::Pose2& goal, bool nearly) {
    forget();
    if (std::hypot(start.x - goal.x, start.y - goal.y) > 7.0) return false;
    to_pose_ = true; away_ = true; to_place_ = false; back_ = 1.5; start_ = start; a_ = goal; b_ = start; try_ = 0; looked_all_ = 0;
    const Room::Least r = room.hull(goal);      // it must have room to stand there
    if (r.edge < num::road_stop || r.thing < kNear || !r.slim) { state_ = State::failed; return false; }
    correct_ = nearly ? 0 : kCorrects;          // these first
    if (!nearly) start_try(room);
    state_ = State::runs;
    return true;
}

void Manoeuvre::put(const chair::Pose2& p, int kind) {          // the next pose, reached by a move of this kind
    if (n_poses_ >= kPoses) return;
    if (!n_legs_ || legs_[n_legs_ - 1].dir != kind) {
        if (n_legs_ >= kLegs || n_poses_ + 2 > kPoses) return;
        const chair::Pose2 last = n_poses_ ? poses_[n_poses_ - 1] : start_;
        legs_[n_legs_++] = {kind, n_poses_, 1};
        poses_[n_poses_++] = last;
    }
    poses_[n_poses_++] = p; ++legs_[n_legs_ - 1].n;
}

// A way of Reeds and Shepp from q to a goal that hits nothing, the cheapest first, into shot_. pieces: directions at most.
bool Manoeuvre::shot(const Room& room, const Node& q, const chair::Pose2& goal, double step, int pieces, int& n) {
    const double dx = (goal.x - q.x) / kRadius, dy = (goal.y - q.y) / kRadius, c = std::cos(q.h), s = std::sin(q.h);
    const double ahead = away_ ? back_ : 1, back = away_ ? 1 : back_;
    static thread_local reeds_shepp::Ways ways;
    reeds_shepp::ways(dx * c + dy * s, -dx * s + dy * c, goal.heading - q.h, ways);
    for (int i = 0; i < ways.n; ++i) {
        auto& w = ways.w[i];
        int was = 0, turns = 0;
        w.cost = 0;
        for (int k = 0; k < w.n; ++k) {
            if (std::abs(w.p[k].length) < 1e-9) continue;
            const int kind = w.p[k].length > 0 ? 1 : -1;
            w.cost += kRadius * std::abs(w.p[k].length) * (kind > 0 ? ahead : back) + (was && was != kind ? 0.25 : 0);
            turns += was != kind; was = kind;
        }
        if (turns > pieces) w.cost = 1e9;
    }
    std::sort(ways.w.begin(), ways.w.begin() + ways.n, [](const auto& a, const auto& b) { return a.cost < b.cost; });
    for (int i = 0; i < std::min(ways.n, kMostWays) && ways.w[i].cost < 1e8; ++i) {
        const auto& w = ways.w[i];
        double x = 0, y = 0, h = 0, least = 9;
        bool good = true;
        n = 0;
        for (int k = 0; k < w.n && good; ++k) {
            const int m = int(std::ceil(kRadius * std::abs(w.p[k].length) / step - 1e-9));
            for (int j = 0; good && j < m; ++j)
                for (int half : {0, 1}) {
                    reeds_shepp::move(x, y, h, w.p[k].turn, w.p[k].length / m / 2);
                    const chair::Pose2 at{q.x + kRadius * (x * c - y * s), q.y + kRadius * (x * s + y * c), q.h + h};
                    good = good && n < int(shot_.size()) && free(room, at.x, at.y, at.heading, least);
                    if (half && good) shot_[n++] = {at, w.p[k].length > 0 ? 1 : -1};
                }
        }
        if (good) return true;
    }
    return false;
}

// Out of the place a little way and straight in again: a shorter piece is lost in the error of its own place. One of the kCorrects such ways.
bool Manoeuvre::correct(const Room& room, int which) {
    constexpr double kOut[] = {0.6, -0.6, 0.45, -0.45, 0.3, -0.3};
    const double d = kOut[which % 6];
    away_ = false;                              // here it is looked for the way it is driven
    now_ = room.hull(start_);
    need_ = {kTries[which / 6].edge, kTries[which / 6].thing};
    const chair::Pose2 out{a_.x + d * std::cos(a_.heading), a_.y + d * std::sin(a_.heading), a_.heading};
    int n = 0;
    n_legs_ = n_poses_ = 0;
    bool good = shot(room, {float(start_.x), float(start_.y), float(start_.heading), 0, -1, 9}, out, 0.05, 2, n);
    if (good) {
        for (int i = 0; i < n; ++i) put(shot_[i].p, shot_[i].kind);
        double least = 9;
        const int m = int(std::ceil(std::abs(d) / 0.05));
        for (int i = 1; i <= m && good; ++i) {
            const double f = d * (1 - double(i) / m);
            const chair::Pose2 p{a_.x + f * std::cos(a_.heading), a_.y + f * std::sin(a_.heading), a_.heading};
            good = free(room, p.x, p.y, p.heading, least);
            put(p, d > 0 ? -1 : 1);
        }
    }
    away_ = true;
    if (!good) n_legs_ = n_poses_ = 0;
    return good;
}

void Manoeuvre::finish(int at, int shots) {
    n_legs_ = n_poses_ = 0;
    const auto& node = large_->node;
    if (away_) {                                // the last first, and each move the other way
        for (int i = shots - 1; i >= 0; --i)
            put(i ? shot_[i - 1].p : chair::Pose2{node[at].x, node[at].y, node[at].h}, -shot_[i].kind);
        for (int i = at; node[i].from >= 0; i = node[i].from) { const Node& q = node[node[i].from]; put({q.x, q.y, q.h}, -node[i].kind); }
    } else {
        static thread_local std::array<int, kPoses> back;
        int n = 0;
        for (int i = at; i > 0 && n < kPoses; i = node[i].from) back[n++] = i;
        while (n) { const Node& q = node[back[--n]]; put({q.x, q.y, q.h}, q.kind); }
        for (int i = 0; i < shots; ++i) put(shot_[i].p, shot_[i].kind);
    }
    state_ = n_legs_ && n_poses_ < kPoses ? State::found : State::failed;
}

Manoeuvre::State Manoeuvre::go_on(const Room& room, int looks) {
    if (state_ != State::runs) return state_;
    const double ahead_costs = away_ ? back_ : 1, back_costs = away_ ? 1 : back_, sharp = 1 / kRadius, soft = 0.4 / kRadius;
    const struct { int kind; double bend; } moves[] = {{1, 0}, {1, soft}, {1, -soft}, {1, sharp}, {1, -sharp}, {-1, 0}, {-1, sharp}, {-1, -sharp}};
    const auto later = [](const Item& a, const Item& b) { return a.f > b.f; };
    auto& node = large_->node; auto& heap = large_->heap;
    double beside, off;
    left_ = looks;
    for (; correct_ < kCorrects && left_ > 0; ++correct_) {
        if (correct(room, correct_)) return state_ = State::found;
        if (correct_ + 1 == kCorrects) start_try(room);
    }
    while (left_ > 0) {
        --left_; ++spent_;
        if (!n_heap_ || spent_ >= kMostLooks[try_] || n_nodes_ + 8 > kNodes || n_heap_ + 8 > kNodes) {
            if (++try_ >= int(std::size(kTries))) return state_ = State::failed;
            start_try(room);
            continue;
        }
        std::pop_heap(heap.begin(), heap.begin() + n_heap_, later);
        const int at = heap[--n_heap_].at;
        const Node q = node[at];
        const int* best = slot(q.x, q.y, q.h);
        if (best && *best >= 0 && *best != at && node[*best].cost < q.cost) continue;
        const int number = looked_++;
        ++looked_all_;
        if (to_pose_ && number % 8 == 0) {
            int n = 0;
            if (shot(room, q, b_, step_, 9, n)) { finish(at, n); return state_; }
        }
        if (to_place_ && at && std::hypot(q.x - b_.x, q.y - b_.y) < 0.12) { finish(at, 0); return state_; }
        if (!to_pose_ && !to_place_ && on(q.x, q.y, q.h, beside, off) - begin_ >= past_ && beside < 0.5 && off < 0.6) { finish(at, 0); return state_; }
        for (const auto& m : moves) {
            const double ds = m.kind * step_, dh = m.bend * ds, mid = q.h + dh / 2;
            Node p{float(q.x + ds * std::cos(mid)), float(q.y + ds * std::sin(mid)), float(q.h + dh), 0, at, int8_t(m.kind)};
            double cost = q.cost + (m.kind > 0 ? ahead_costs : back_costs) * step_ + (q.kind != 9 && q.kind != m.kind ? 0.25 : 0) + 0.05 * std::abs(dh), least = 9;
            int* was = slot(p.x, p.y, p.h);
            if (!was || (*was >= 0 && cost >= node[*was].cost - 1e-6)) continue;                // first what costs little to ask
            if (!free(room, p.x, p.y, p.h, least)) continue;
            cost += step_ * std::max(0.0, 1 - least / 0.3);     // rather in the middle
            if (*was >= 0 && cost >= node[*was].cost - 1e-6) continue;
            if (!free(room, q.x + ds / 2 * std::cos(mid), q.y + ds / 2 * std::sin(mid), q.h + dh / 2, least)) continue;
            p.cost = float(cost);
            *was = n_nodes_;
            node[n_nodes_] = p;
            double f = cost;
            if (to_pose_ || to_place_) f += std::hypot(b_.x - p.x, b_.y - p.y);
            else { const double s = on(p.x, p.y, p.h, beside, off); f += std::max(0.0, past_ - (s - begin_)) + 0.5 * std::max(0.0, beside - 0.5); }
            heap[n_heap_++] = {float(f), n_nodes_++};
            std::push_heap(heap.begin(), heap.begin() + n_heap_, later);
        }
    }
    return state_;
}

}  // namespace planner
