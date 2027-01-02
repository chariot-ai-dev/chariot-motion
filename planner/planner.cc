#include "planner/planner.hh"

#include <algorithm>
#include <cmath>
#include <ctime>

#include "chair/numbers.hh"
#include "planner/manoeuvre.hh"
#include "planner/motion.hh"
#include "planner/room.hh"
#include "planner/route.hh"
#include "planner/share.hh"
#include "planner/solver/solver.hh"

namespace planner {
namespace num = chair::num;
using chair::Command;
namespace {
constexpr double kMid = (num::hull_front - num::hull_rear) / 2;
constexpr double kThere = num::goal_near;
constexpr double kOff = num::park_near / 2, kAskew = num::park_turn / 2;         // from a goal that is a pose: what it aims for; the whole is what counts as parked
constexpr int kCorrections = 3;                 // of a manoeuvre, then it stands as it is
constexpr double kBack = 0.8, kAside = 1.5;     // m it backs up when asked to; m it goes to make room
constexpr double kStuck = 0.5;                  // s with no way on before it looks for a manoeuvre
constexpr double kWorth = 0.3, kWaits = 0.5, kAsked = 1.0;      // m: a way back to make room is at least so long; m kept to who waits behind; s it stands asked to yield before it
constexpr double kRetreat = 2.0;                // m it goes back the way it came, where it finds no other
constexpr int kOuts = 3;                        // times it goes out of a place again the way it came, to begin anew
constexpr double kPause = 5.0;                  // s it stands when it has found none, before it looks again
constexpr int kLeads = 3;                       // steps together that the line must lead on before a second manoeuvre from one place is left for it
constexpr double kAgain = 0.6;              // m along a second manoeuvre from one place before the line is asked again
constexpr double kOnward = 2.0;                  // m the line must lead on before a manoeuvre's last piece is left for it
constexpr double kLastPiece = 1.0;               // m before the goal: from here on the line stays
constexpr int kTricks = 3, kSearches = 12;      // searches from one place; and for one parking in all
constexpr int kLooks = 4000;                   // of the search at the outline, in one step

bool finite(const chair::Pose2& p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.heading); }
double seconds(uint64_t a, uint64_t b) { return a >= b ? 1e-9 * double(a - b) : -1e-9 * double(b - a); }      // a - b
}  // namespace

struct Planner::Inside {
    explicit Inside(const Settings& s) : set(s), watch(s.watch ? s.watch : [] { return uint64_t(0); }), share(num::hull_side, num::hull_front, num::hull_rear) {}
    Settings set;
    uint64_t (*watch)();
    Trace trace;
    Room room;
    Route route;
    Share share;
    Manoeuvre turn;
    Solver solver;
    Lane lane;
    uint32_t seq = 0, generation = 0, epoch = 0;
    bool known = false;                         // generation and epoch are
    State last;                                 // the last pose that was one, for the way to stop when there is none
    uint64_t last_ns = 0;
    uint64_t shared_ns = 0, stuck_ns = 0;
    // a manoeuvre
    chair::Pose2 park_goal; uint32_t park_leg = 0; bool parks = false;
    int leg = 0, from = 0, tricks = 0; chair::Pose2 trick_at, trick_goal, place_at, retreat_at; int retreats = 0, prefer = 0; bool homeward = false; uint64_t person_ns = 0, home_ns = 0, yield_ns = 0;
    std::array<chair::Pose2, 400> been{}; int n_been = 0, searches = 0; int outs = 0; bool outward = false;              // where it went since it began to park
    // backing up
    bool backs = false; chair::Pose2 back_from;
    bool arrived = false; chair::Pose2 arrived_at;
    Route::Line last_line; chair::Pose2 last_goal;              // the last piece before a goal
    bool find_line(const State&, const chair::Pose2& goal, bool goes);
    std::array<Passer, 32> who{};
    int n_who = 0;
    std::array<Mover, 32> mover{};
    std::array<double[2], kTicks + Share::kLine> way{};
    Share::Out shared;
    Route::Line line;
    chair::Plan other;
    std::array<chair::Pose2, 2> straight{};

    void forget() {
        share.forget(); route.forget(); turn.forget();
        parks = backs = arrived = false; last_line.n = 0; n_been = 0; outs = 0; leg = from = tricks = 0; stuck_ns = shared_ns = 0;
    }

    Why begin(uint64_t now, const chair::PoseAt&, const chair::MapView&, const chair::Tracks&, const chair::Permit&, State&, bool& mapped);
    Why go(uint64_t now, const State&, const chair::Permit&, const chair::Tracks&, const Modes*, double wish, chair::Plan&, bool& laned, Bounds&);
    Why park(const State&, const chair::Permit&, chair::Plan&, bool& laned, Bounds&);
    Why out_again(const State&);
    bool retreat(const State&);
    bool waits_behind(const State&, double length) const;
    bool makes_room(uint64_t now, const State&, Why);
    Why lets_cross(const State&, double wish, Bounds&, chair::Plan&, bool& laned, Drive&, Why);
    int led = 0;                                // steps for which the line has led on from a manoeuvre's last piece
    bool for_person = false;                    // what the permit allows less is for a person
    double lets = num::speed_max;               // m/s: what the guard lets through, whatever is allowed
    double chosen = -1;                         // m/s: the speed at which it lets somebody cross; < 0: nobody crosses
    // since when it drives with something in the box, and how much room there was then. Until it is clear again, or a manoeuvre begins from there.
    bool in_box = false; double in_gone = 0, in_thing = 0, in_edge = 0; chair::Pose2 in_at;
    void watch_box(const State& s) {
        const Room::Least r = room.hull(s.p);
        if (r.still_clear || turn.state() == Manoeuvre::State::found) { in_box = false; return; }
        if (!in_box) { in_box = true; in_gone = 1e-6; in_thing = r.thing; in_edge = r.edge; }
        else in_gone += std::hypot(s.p.x - in_at.x, s.p.y - in_at.y);
        in_at = s.p;
    }
    void note(const State& s) {                 // where it went; the oldest half is dropped when it is full
        if (n_been && std::hypot(been[n_been - 1].x - s.p.x, been[n_been - 1].y - s.p.y) <= 0.05) return;
        if (n_been == int(been.size())) { n_been /= 2; std::copy(been.end() - n_been, been.end(), been.begin()); }
        been[n_been++] = s.p;
    }
    Why back(const State&, double length, double wish, chair::Plan&, bool& laned, Bounds&);
    Why legs(const State&, chair::Plan&, bool& laned, Bounds&, bool& done);
    bool moved(const State& s) const { return std::hypot(s.p.x - turn.start().x, s.p.y - turn.start().y) > 0.05 || std::abs(chair::wrap(s.p.heading - turn.start().heading)) > 0.05; }
    Why driven(const State&, const Bounds&, chair::Plan&, bool& laned, Drive&);
};

Planner::Planner(const Settings& s) : in_(new Inside(s)) {}
Planner::~Planner() = default;
const Trace& Planner::trace() const { return in_->trace; }
bool Planner::has_solver() const { return in_->solver.ready(); }
void Planner::forget() { in_->forget(); }
void Planner::step(uint64_t now, const chair::PoseAt& pose, const chair::MapView& map, const chair::Tracks& tracks, const chair::Permit& permit, chair::Plan& out) {
    step(now, pose, map, tracks, permit, nullptr, out);
}

// What must be right before anything is driven; the state now, in any case.
Why Planner::Inside::begin(uint64_t now, const chair::PoseAt& pose, const chair::MapView& map, const chair::Tracks& tracks, const chair::Permit& permit, State& s, bool& mapped) {
    mapped = false;
    Why why = Why::none;
    const double lead = 1e-3 * std::min(10.0, std::max(0.0, double(pose.clock_err_ms)));                  // the mapping of the clocks may be off by so much
    const double old = seconds(now, pose.t_ns);
    const bool numbers = finite(pose.p) && std::isfinite(pose.v) && std::isfinite(pose.w) && std::abs(pose.v) < 5 && std::abs(pose.w) < 10;
    if (!pose.t_ns || !numbers || old < -lead || old > num::pose_age_max) why = Why::pose;
    if (numbers && pose.t_ns && old >= -lead && old < 1.0) { s = after({pose.p, pose.v, pose.w}, std::max(0.0, old)); last = s; last_ns = now; }
    else {                                      // the last one known, as it went on since; and before there was any, where it says it is, at rest
        const double since = last_ns ? seconds(now, last_ns) : 1e9;
        if (since >= 0 && since < 1.0) s = after(last, since);
        else if (last_ns) { s = last; s.v = s.w = 0; }
        else { s = {}; if (finite(pose.p)) s.p = pose.p; }
    }
    if (why != Why::none) return why;
    if (known && pose.epoch != epoch) { forget(); }             // a new frame: nothing older may be joined with it
    epoch = pose.epoch;

    n_who = 0;
    const double tracked = seconds(now, tracks.t_ns);
    bool people = tracks.t_ns && tracks.epoch == pose.epoch && tracked >= -lead && tracked <= num::view_age_stop && tracks.n <= tracks.t.size();
    const double of_map = seconds(now, map.t_ns);
    std::array<Body, 32> body{};
    for (uint32_t i = 0; people && i < tracks.n; ++i) {
        const chair::Track& t = tracks.t[i];
        if (!std::isfinite(t.x + t.y + t.vx + t.vy + t.p_xx + t.p_yy + t.radius) || std::abs(t.vx) > 60 || std::abs(t.vy) > 60) { people = false; break; }
        const double sigma = std::sqrt(std::max(0.0f, std::max(t.p_xx, t.p_yy))), r = std::min(3.0, std::max(0.15, double(t.radius)));
        // its near end: what the place is uncertain by, above what the numbers for the distances take for granted
        who[n_who] = {t.x + t.vx * tracked, t.y + t.vy * tracked, t.vx, t.vy, r + std::min(0.3, std::max(0.0, sigma - 0.07)), t.id};
        const double then = tracked - of_map;   // from the tracks' time to the map's
        body[n_who] = {t.x + t.vx * then, t.y + t.vy * then, r};
        const bool wheels = t.kind == chair::TrackKind::cyclist || t.kind == chair::TrackKind::vehicle;
        mover[n_who] = {who[n_who].x, who[n_who].y, t.vx, t.vy, std::min(1.0, r), wheels, t.id, nullptr};
        ++n_who;
    }
    const bool good_map = map.valid() && map.epoch == pose.epoch && of_map >= -lead && of_map <= num::view_age_stop;
    mapped = good_map && room.take(map, s.p, body.data(), n_who, set.uses);

    if (!permit.fresh(now)) return Why::permit;
    if (known && permit.generation < generation) return Why::old_generation;
    if (!known || permit.generation > generation) { const bool first = !known; known = true; generation = permit.generation; if (!first) { route.forget(); turn.forget(); parks = backs = false; tricks = 0; stuck_ns = 0; } }
    if (permit.command == Command::stop || permit.command == Command::wait || permit.command == Command::hand_over) return Why::asked;
    if (!(permit.v_max > 0) || !std::isfinite(permit.v_max)) return Why::asked;
    if (!mapped) return Why::map;
    if (!people) return Why::tracks;            // nobody said who is there: that is not "nobody is there"
    return Why::none;
}

// The lane's speeds into out.way, and what it means if there are none.
Why Planner::Inside::driven(const State& s, const Bounds& most, chair::Plan& out, bool& laned, Drive& d) {
    Bounds b = most;
    b.comes = set.comes; b.hard = set.comes && for_person;
    d = drive(s, lane, b, room, who.data(), n_who, out);
    laned = d.ok && out.n_way;
    if (!d.ok) return lane.dir * s.v < -0.03 ? Why::speed : d.held == Held::person ? Why::person : Why::no_way;
    if (out.n_way) return Why::none;
    return d.held == Held::person ? Why::person : Why::no_way;
}

Why Planner::Inside::back(const State& s, double length, double wish, chair::Plan& out, bool& laned, Bounds& most) {
    if (s.v > 0.03) return Why::speed;          // first it stands
    if (!backs) { backs = true; back_from = s.p; }
    const double c = std::cos(back_from.heading), q = std::sin(back_from.heading);
    straight[0] = {back_from.x + c, back_from.y + q, back_from.heading};
    straight[1] = {back_from.x - length * c, back_from.y - length * q, back_from.heading};
    int i = 0;
    steer(s, straight.data(), 2, -1, i, lane);
    if (lane.n < 2) return Why::arrived;
    const double old = room.age(s.p, -1, 0.25);
    if (old > num::view_age_stop) return Why::view_old;
    most = {std::min(wish, old > num::view_age_other ? num::speed_creep : num::speed_back), false};
    Drive d;
    return driven(s, most, out, laned, d);
}

// Whether somebody is behind the chair, where it would come or close to that: not at people who wait there, even if it could stop before them.
bool Planner::Inside::waits_behind(const State& s, double length) const {
    const double c = std::cos(s.p.heading), q = std::sin(s.p.heading);
    for (int i = 0; i < n_who; ++i) {
        const double a = (who[i].x - s.p.x) * c + (who[i].y - s.p.y) * q, b = -(who[i].x - s.p.x) * q + (who[i].y - s.p.y) * c;
        if (a < 0 && a > -(num::hull_rear + length + kWaits + who[i].r) && std::abs(b) < num::hull_side + num::person_slow + who[i].r) return true;
    }
    return false;
}

// Asked to yield, and aside there is no way: a little back, as one leg that is worth it. Not for a moment's word, not at people behind, not over what it does not see.
bool Planner::Inside::makes_room(uint64_t now, const State& s, Why why) {
    if (why == Why::none || why == Why::arrived || std::abs(s.v) > 0.03) { yield_ns = 0; return false; }
    if (!yield_ns) yield_ns = now;
    if (seconds(now, yield_ns) < kAsked || waits_behind(s, kBack / 2) || room.age(s.p, -1, 0.25) > num::view_age_stop) return false;
    const Room::Least begin = room.hull(s.p);
    for (double on = 0.05; on < kWorth + 0.01; on += 0.05) {
        const Room::Least r = room.hull({s.p.x - on * std::cos(s.p.heading), s.p.y - on * std::sin(s.p.heading), s.p.heading});
        if (r.edge < num::road_stop || (begin.still_clear && !r.still_clear)) return false;
    }
    return true;
}

// Drives the legs of the manoeuvre that was found, one after the other.
Why Planner::Inside::legs(const State& s, chair::Plan& out, bool& laned, Bounds& most, bool& done) {
    done = false;
    trace.manoeuvres = true;
    while (leg < turn.legs()) {
        const Manoeuvre::Leg& l = turn.leg(leg);
        if (l.dir * s.v < -0.03) return Why::speed;             // still from the leg before
        steer(s, turn.poses(l), l.n, l.dir, from, lane);
        if (lane.n > 1) {
            const chair::Pose2& p = turn.poses(l)[from];
            if (std::hypot(p.x - s.p.x, p.y - s.p.y) > 0.4) { turn.forget(); return Why::no_way; }        // it is somewhere else by now
            most = {num::speed_creep, true, parks, homeward || outward};
            if (l.dir < 0 && room.age(s.p, -1, 0.25) > num::view_age_stop) return Why::view_old;           // backwards only over what it sees now
            Drive d;
            const Why why = driven(s, most, out, laned, d);
            if (why == Why::none || why == Why::person || d.free > 0.03) return why;
            if (std::abs(s.v) < 0.02 && d.free < 0.03 && d.held != Held::no) turn.forget();                // it found something in its way: look again
            if (d.held != Held::no) return why;
        }
        if (std::abs(s.v) > 0.02) return Why::no_way;
        ++leg; from = 0;
    }
    done = true;
    return Why::arrived;
}

// The way it came is one that it could drive: where no other is found, back along it a little, and anew from there. Not for ever at one place.
bool Planner::Inside::retreat(const State& s) {
    if (std::hypot(retreat_at.x - s.p.x, retreat_at.y - s.p.y) > 1.5) { retreats = prefer = 0; retreat_at = s.p; }
    if (retreats >= kOuts || n_been < 2 || waits_behind(s, kRetreat)) return false;
    been[n_been - 1] = s.p;
    int i = n_been - 1; double long_ = 0;
    for (; i > 0 && long_ < kRetreat; --i) long_ += std::hypot(been[i].x - been[i - 1].x, been[i].y - been[i - 1].y);
    if (long_ < 0.3) return false;
    ++retreats; leg = from = tricks = searches = 0; stuck_ns = person_ns = 0;
    homeward = true;
    turn.back(been.data() + i, n_been - i);
    n_been = i + 1;
    return true;
}

// From here there is no way into the place. From half way in that says nothing of the place: out again the way it came, and once more from there. Outside, or
// after kOuts of those, it is the answer.
Why Planner::Inside::out_again(const State& s) {
    if (outs >= kOuts || n_been < 2 || std::hypot(been[0].x - s.p.x, been[0].y - s.p.y) < 0.15) return Why::no_room;
    ++outs; outward = true; leg = from = tricks = searches = 0;
    been[n_been - 1] = s.p;
    turn.back(been.data(), n_been);
    n_been = 0;
    return Why::searching;
}

Why Planner::Inside::park(const State& s, const chair::Permit& permit, chair::Plan& out, bool& laned, Bounds& most) {
    if (!permit.has_goal || !finite(permit.goal)) return Why::no_goal;
    if (permit.leg > uint32_t(kCorrections)) return Why::no_room;
    const chair::Pose2& g = permit.goal;
    if (!parks || park_leg != permit.leg || std::hypot(g.x - park_goal.x, g.y - park_goal.y) > 0.01 || std::abs(chair::wrap(g.heading - park_goal.heading)) > 0.01) {
        if (std::hypot(g.x - park_goal.x, g.y - park_goal.y) > 0.01 || park_leg != permit.leg) { n_been = 0; outs = 0; }              // the same place once more: the way it came still holds
        parks = true; park_goal = g; park_leg = permit.leg; leg = from = 0; tricks = searches = 0; outward = false;
        turn.forget();
    }
    const double dx = g.x - s.p.x, dy = g.y - s.p.y;
    note(s);
    if (turn.state() != Manoeuvre::State::found && std::hypot(dx, dy) < kOff && std::abs(chair::wrap(g.heading - s.p.heading)) < kAskew) return Why::arrived;
    if (turn.state() == Manoeuvre::State::none) {
        if (std::abs(s.v) > 0.02 || std::abs(s.w) > 0.05) return Why::speed;                               // it looks from where it stands
        // Stopped on its way (a brake, somebody) it looks again from there. Only what leads nowhere twice and again from one place counts as no way.
        if (std::hypot(trick_at.x - s.p.x, trick_at.y - s.p.y) > 0.1 || std::abs(chair::wrap(trick_at.heading - s.p.heading)) > 0.1) { tricks = 0; trick_at = s.p; }
        if (tricks >= kTricks || searches >= kSearches) return out_again(s);
        ++tricks; ++searches; leg = from = 0;
        turn.into(room, s.p, g, permit.leg > 0);
    }
    if (turn.state() == Manoeuvre::State::runs) {
        trace.manoeuvres = true;
        if (moved(s)) { turn.forget(); --tricks; --searches; } else turn.go_on(room, kLooks);               // pushed: the search was for another place
        return Why::searching;
    }
    if (turn.state() == Manoeuvre::State::failed) return out_again(s);                                     // the place, or every way to it from here, is too narrow
    if (turn.state() != Manoeuvre::State::found) return Why::no_way;
    bool done;
    const Why why = legs(s, out, laned, most, done);
    if (!outward || (!done && turn.state() == Manoeuvre::State::found)) return why;
    outward = false; turn.forget();             // it is out again, or something is in that way too: not there, but ready to look once more
    return Why::searching;
}

// Somebody crosses, from aside or from behind, and may not give way. Braking late ends with the chair standing in their way: so the speeds are compared by how
// near they come in all the seconds ahead, those included in which it stands. Early before them, or early slow enough to let them pass.
// It drives on only if that leaves them kPasses; if no speed does, it stops: never does it take a chance at their cost. And never faster than it may (wish).
Why Planner::Inside::lets_cross(const State& s, double wish, Bounds& most, chair::Plan& out, bool& laned, Drive& d, Why why) {
    constexpr double kWell = num::person_slow + 0.1, kPasses = num::person_creep;        // m: so far from everybody nothing is compared; and what driving on must leave them
    const double now = crossed(s, out, who.data(), n_who);
    if (now >= (chosen < 0 ? kPasses : kWell)) { chosen = -1; return why; }         // what it began it ends when they are well past
    const double before = chosen, pace = most.v;
    const bool drives = out.n_way > 0;
    double best = drives && now < kPasses ? -1.0 : now + 0.05, v = drives && now < kPasses ? 0.0 : -1.0;        // as it is now is no choice, if that is too near
    for (double part : {1.0, 0.75, 0.5, 0.3, 0.15, 0.0}) {
        const double at = part * wish;
        if (std::abs(at - pace) < 0.02) continue;
        other = out; bool other_laned = false; Drive q;
        most.v = std::max(at, 0.02);
        if (part > 0) { if (driven(s, most, other, other_laned, q) != Why::none) continue; } else { other.n_way = 0; rest(s, lane, other); }
        double least = std::min(kWell, crossed(s, other, who.data(), n_who));
        if (part > 0 && least < kPasses) continue;
        if (std::abs(at - before) < 0.02) least += 0.05;        // what it began it goes on with
        if (least > best + 0.01) { best = least; v = at; }
    }
    most.v = pace; chosen = v;
    if (v < 0) return why;
    most.v = std::max(v, 0.02);
    if (v > 0) return driven(s, most, out, laned, d);
    out.n_way = 0; laned = false; rest(s, lane, out);
    return Why::person;
}

// The line to the goal, for the outline's middle. base_link shall come to the goal, so the line goes on there as far as the middle is ahead of it, in its own
// last direction. On the last metre it stays what it is: from a middle that is over the goal already no line leads there.
bool Planner::Inside::find_line(const State& s, const chair::Pose2& goal, bool goes) {
    const double mx = s.p.x + kMid * std::cos(s.p.heading), my = s.p.y + kMid * std::sin(s.p.heading);
    if (goes && last_line.n && std::hypot(goal.x - last_goal.x, goal.y - last_goal.y) < 0.1) {
        int k = 0;
        const auto away = [&](int i) { return std::hypot(last_line.p[i][0] - mx, last_line.p[i][1] - my); };
        for (int i = 1; i < last_line.n; ++i) if (away(i) < away(k)) k = i;
        if (away(k) < 0.8 && std::hypot(goal.x - s.p.x, goal.y - s.p.y) < 2 * kLastPiece) {
            line = last_line; line.moved = false;
            return true;
        }
    }
    last_line.n = 0;
    if (!route.find(room, mx, my, s.p.heading, goal, line)) return false;
    if (!goes || !line.whole) return true;
    const double* e = line.p[line.n - 1];
    int b = line.n - 2;
    while (b > 0 && std::hypot(line.p[b][0] - e[0], line.p[b][1] - e[1]) < 0.5) --b;
    const bool near = std::hypot(goal.x - s.p.x, goal.y - s.p.y) < 2 * kLastPiece;     // then from the axle on, for that is what shall get there
    const double ex = e[0] - (near ? s.p.x : line.p[b][0]), ey = e[1] - (near ? s.p.y : line.p[b][1]), u = std::hypot(ex, ey);
    for (double on : {kMid, 0.5 * kMid}) {                      // less, if there is no room for the middle there
        const double x = e[0] + on * ex / u, y = e[1] + on * ey / u;
        if (!(u > 1e-6) || line.n >= Route::kMost || room.known(x, y) < num::box_side + num::plan_spare) continue;
        line.p[line.n][0] = x; line.p[line.n++][1] = y;
        break;
    }
    if (std::hypot(goal.x - mx, goal.y - my) < kLastPiece) { last_line = line; last_goal = goal; }
    return true;
}
Why Planner::Inside::go(uint64_t now, const State& s, const chair::Permit& permit, const chair::Tracks& tracks, const Modes* modes, double wish, chair::Plan& out, bool& laned, Bounds& most) {
    for_person = permit.reason == chair::Reason::person;
    const double mx = s.p.x + kMid * std::cos(s.p.heading), my = s.p.y + kMid * std::sin(s.p.heading);
    chair::Pose2 goal = permit.goal;
    bool has = permit.has_goal && finite(goal);
    if (permit.command == Command::follow)
        for (uint32_t i = 0; i < tracks.n; ++i) {
            const chair::Track& t = tracks.t[i];
            const double fast = std::hypot(t.vx, t.vy), ahead = (t.x - mx) * std::cos(s.p.heading) + (t.y - my) * std::sin(s.p.heading);
            if (t.id != permit.target || !permit.target || ahead < 0.3) continue;
            // behind them as far as it goes in a second and a little, and no faster than they do
            const double gapped = std::hypot(t.x - mx, t.y - my) - (num::hull_front - kMid) - t.radius;
            wish = std::min(wish, std::max(0.0, fast + 0.5 * (gapped - 0.5 - 0.8 * fast)));
            const double ux = fast > 0.25 ? t.vx / fast : (t.x - mx) / std::hypot(t.x - mx, t.y - my), uy = fast > 0.25 ? t.vy / fast : (t.y - my) / std::hypot(t.x - mx, t.y - my);
            goal = {t.x + 2 * ux, t.y + 2 * uy, 0}; has = true;
            break;
        }
    if (!has) return Why::no_goal;
    if (turn.state() != Manoeuvre::State::none && permit.command != Command::follow && std::hypot(goal.x - trick_goal.x, goal.y - trick_goal.y) > 0.3) turn.forget();       // for another goal
    if (turn.state() == Manoeuvre::State::runs) {
        trace.manoeuvres = true;
        if (moved(s)) { turn.forget(); return Why::searching; }
        if (turn.go_on(room, kLooks) == Manoeuvre::State::runs) return Why::searching;
        leg = from = 0;
    }
    const bool turns = turn.state() == Manoeuvre::State::found;
    if (retreats && std::hypot(retreat_at.x - s.p.x, retreat_at.y - s.p.y) > 2.5) retreats = prefer = 0;       // past it
    if (!turns) homeward = false;
    watch_box(s);
    // on its way back, and somebody stands there too, or it is not seen: not for ever, for before it may be free by now
    if (!homeward || std::abs(s.v) > 0.03) home_ns = now;
    else if (seconds(now, home_ns) > kPause) { turn.forget(); homeward = false; out.n_way = 0; laned = false; return Why::searching; }
    note(s);
    // ahead in its last piece: the line again as soon as that leads on from here
    // stuck once more at one place: then farther along it first, for the line from there led nowhere, and only if it leads on for some steps together
    const bool again = searches >= 2, on = !again || std::hypot(s.p.x - turn.start().x, s.p.y - turn.start().y) > kAgain;
    const bool last = turns && on && leg + 1 == turn.legs() && turn.leg(leg).dir > 0 && s.v > 0.05;
    if (!last) led = 0;
    if (turns && !last) {
        bool done;
        const Why why = legs(s, out, laned, most, done);
        if (!done) return why;
        turn.forget(); share.forget(); route.forget(); last_line.n = 0; stuck_ns = 0;
    }
    // The goal is base_link's pose, while the line is one of the outline's middle: it goes on past the goal (find_line).
    const bool goes = permit.command != Command::follow;
    const double far = goes ? std::hypot(goal.x - s.p.x, goal.y - s.p.y) : std::hypot(goal.x - mx, goal.y - my);
    // it has arrived when it is there and slow, or is over it; then it stays so, or it would turn round for the last centimetres
    const bool there = goes && far < kThere;
    if (there && (std::abs(s.v) < 0.05 || (goal.x - s.p.x) * std::cos(s.p.heading) + (goal.y - s.p.y) * std::sin(s.p.heading) < 0)) { arrived = true; arrived_at = goal; }
    if (arrived && goes && far < 2 * kThere && std::hypot(goal.x - arrived_at.x, goal.y - arrived_at.y) < 0.1) return Why::arrived;
    arrived = false;
    const double old = room.age(s.p, 1, 0.25);
    if (old > num::view_age_stop) return Why::view_old;
    if (old > num::view_age_front) wish = std::min(wish, num::speed_slow);

    // A goal near by and to the side: the circle through the axle and the goal is the bend it takes. Too fast for it, the chair would go round and round it; too
    // sharp for a car, or behind it: a manoeuvre, not a round through the room.
    bool beside = false;
    if (goes && permit.command != Command::yield && far < 2 * kLastPiece && far > kThere) {
        const double x = (goal.x - s.p.x) * std::cos(s.p.heading) + (goal.y - s.p.y) * std::sin(s.p.heading), y = (goal.y - s.p.y) * std::cos(s.p.heading) - (goal.x - s.p.x) * std::sin(s.p.heading);
        const double bend = 2 * std::abs(y) / (far * far);
        beside = x < 0 || bend > 1 / num::turn_radius_min;
        if (bend > 1e-3) wish = std::min(wish, std::max(num::speed_creep, 0.7 * num::turn_max / bend));
    }
    Why why = Why::no_way;
    Drive d;
    const bool lined = find_line(s, goal, goes);
    double length = wish * 4.8 + wish * wish / (2 * num::decel_comfort) + 0.5;
    if (permit.command == Command::yield) length = kAside;
    if (lined) {
        int n = 0;
        double pace = wish;
        if (set.share) {
            for (int i = 0; i < n_who; ++i) {
                mover[i].motions = nullptr;
                if (modes) for (uint32_t k = 0; k < std::min<uint32_t>(modes->n, 32); ++k) if (modes->m[k].id == mover[i].id) mover[i].motions = &modes->m[k].p;
            }
            std::array<Share::Point, Route::kMost> p;
            for (int i = 0; i < line.n; ++i) p[i] = {line.p[i][0], line.p[i][1]};
            double dt = shared_ns ? seconds(now, shared_ns) : 0.1;
            if (!(dt > 0) || dt > 1.0) { share.forget(); dt = 0.1; }
            shared_ns = now;
            Share::Extra extra;
            extra.moved = line.moved;
            extra.side = permit.side == chair::Side::left ? 1 : permit.side == chair::Side::right ? -1 : retreats ? prefer : 0;       // straight up to them it did not get past: this time to one side, then to the other
            extra.spare = num::box_side - num::hull_side;       // the last check lets nothing into the driving box
            if (std::isfinite(permit.room)) extra.spare = std::max(extra.spare, std::min(num::thing_slow, double(permit.room) - (num::road_stop - num::thing_stop)));
            if (share.plan(p.data(), line.n, mx, my, s.p.heading, std::max(0.0, s.v), wish, room, mover.data(), n_who, dt, shared, extra)) {
                for (int i = 0; i < shared.n; ++i) { way[n][0] = shared.way[i].x; way[n++][1] = shared.way[i].y; }
                pace = shared.pace;
                if (shared.person >= 0) trace.person = mover[shared.person].id;
            } else share.forget();
        }
        if (!n) for (; n < line.n; ++n) { way[n][0] = line.p[n][0]; way[n][1] = line.p[n][1]; }
        trace.pace = float(pace);
        if (line.whole) {                       // the plan goes on past the goal: cut there
            const double* e = line.p[line.n - 1]; const double* b = line.p[line.n - 2];
            const double ux = e[0] - b[0], uy = e[1] - b[1], u = std::hypot(ux, uy);
            int k = 1;
            while (k < n && (std::hypot(way[k][0] - e[0], way[k][1] - e[1]) > 2.0 || (way[k][0] - e[0]) * ux + (way[k][1] - e[1]) * uy < 0)) ++k;
            if (k < n) {
                const double a = ((way[k - 1][0] - e[0]) * ux + (way[k - 1][1] - e[1]) * uy) / u, c = ((way[k][0] - e[0]) * ux + (way[k][1] - e[1]) * uy) / u, f = c > a ? std::min(1.0, std::max(0.0, -a / (c - a))) : 1.0;
                way[k][0] = way[k - 1][0] + f * (way[k][0] - way[k - 1][0]); way[k][1] = way[k - 1][1] + f * (way[k][1] - way[k - 1][1]);
                n = k + 1;
            }
            // Sharing may end beside the line, up to half a metre: with nobody there the last piece leads onto its end.
            if (goes && !trace.person && std::hypot(way[n - 1][0] - e[0], way[n - 1][1] - e[1]) < 1.0) {
                while (n > 2 && std::hypot(way[n - 2][0] - e[0], way[n - 2][1] - e[1]) < 2 * kLastPiece) --n;
                way[n - 1][0] = e[0]; way[n - 1][1] = e[1];
                // its direction comes from the line where it has become short, or from behind the chair
                if (std::hypot(way[n - 2][0] - e[0], way[n - 2][1] - e[1]) < 0.7) { way[0][0] = e[0] - ux / u; way[0][1] = e[1] - uy / u; way[1][0] = e[0]; way[1][1] = e[1]; n = 2; }
            }
        }
        most = {pace, false};
        if (in_box) { most.since = in_gone; most.thing = in_thing; most.edge = in_edge; }
        const double fast = std::max(pace, std::max(s.v, 0.3));
        steer(s, way.data(), n, fast, fast, length, line.whole, lane);
        why = driven(s, most, out, laned, d);
        // Too wide for the room at this speed: slower farther on, where the bend is, if it then gets farther in the time of a plan.
        if (d.held == Held::thing || d.held == Held::edge) {
            double best = fast, got = d.length, tried = fast;
            for (double slower : {num::speed_slow, num::speed_creep}) {
                if (slower >= fast) continue;
                steer(s, way.data(), n, fast, slower, length, line.whole, lane);
                why = driven(s, most, out, laned, d);
                tried = slower;
                if (d.length > got + 0.1) { got = d.length; best = slower; }
            }
            if (tried != best) { steer(s, way.data(), n, fast, best, length, line.whole, lane); why = driven(s, most, out, laned, d); }
        }
        if (pace == 0 && why == Why::no_way) why = Why::person;
        why = lets_cross(s, wish, most, out, laned, d, why);
    }
    beside = beside && tricks < kTricks && turn.state() != Manoeuvre::State::failed;
    if (beside && why == Why::none) { out.n_way = 0; laned = false; why = Why::no_way; }
    if (last) {
        const bool leads = why == Why::none && (d.held == Held::no || d.free >= kOnward);
        led = leads ? led + 1 : 0;
        if (!leads || (again && led < kLeads)) {
            bool done;
            out.n_way = 0; laned = false;
            why = legs(s, out, laned, most, done);
            if (!done) return why;
            why = Why::no_way;
        }
        turn.forget(); stuck_ns = 0; led = 0;
        return why;
    }
    // no way on because of what stands there: after a moment it looks for a manoeuvre, if it may drive
    if (there && why != Why::none) return Why::arrived;
    // somebody stands in the way, and has for a while, and there is no way past them from here
    if (why == Why::person && std::abs(s.v) < 0.05 && permit.command != Command::yield && permit.command != Command::follow) {
        bool stands = true;
        for (int i = 0; i < n_who; ++i) if (who[i].id == d.who && std::hypot(who[i].vx, who[i].vy) > 0.15) stands = false;
        if (!stands || !person_ns) person_ns = now;
        if (seconds(now, person_ns) > kPause) { person_ns = now; trick_goal = goal; if (retreat(s)) { prefer = prefer > 0 ? -1 : 1; trace.manoeuvres = true; return Why::searching; } }
    } else if (why == Why::none && std::abs(s.v) > 0.1) person_ns = 0;
    const bool shut = why == Why::no_way && std::abs(s.v) < 0.05;
    if (!shut) { if (why == Why::none && std::abs(s.v) > 0.1) stuck_ns = 0; return why; }
    if (!stuck_ns) stuck_ns = now;
    // It came past the goal, or to a stand beside it: there by a manoeuvre, not by a round through the room.
    if (goes && permit.command != Command::yield && (last_line.n || beside) && far < 2 * kLastPiece && turn.state() != Manoeuvre::State::failed && tricks < kTricks) {
        if (std::hypot(trick_goal.x - goal.x, trick_goal.y - goal.y) > 0.3) tricks = 0;
        ++tricks; trick_at = s.p; trick_goal = goal; stuck_ns = 0; leg = from = 0;
        if (turn.to(room, s.p, goal.x, goal.y)) { trace.manoeuvres = true; return Why::searching; }
    }
    last_line.n = 0;                            // what was the last piece leads nowhere: look anew
    if (lined && permit.command != Command::yield && seconds(now, stuck_ns) > kStuck) {
        // Each manoeuvre may bring it a little farther round a corner: only what leads nowhere counts. After kTricks of those, or many at one place, it pauses;
        // not for good, for what stood in its way may be gone.
        if (std::hypot(trick_at.x - s.p.x, trick_at.y - s.p.y) > 0.1 || std::abs(chair::wrap(trick_at.heading - s.p.heading)) > 0.15) { tricks = 0; trick_at = s.p; }
        if (std::hypot(place_at.x - s.p.x, place_at.y - s.p.y) > 1.5) { searches = 0; place_at = s.p; }
        if (turn.state() == Manoeuvre::State::failed || tricks >= kTricks) {
            turn.forget(); trick_goal = goal;
            if (retreat(s)) { trace.manoeuvres = true; return Why::searching; }
        }
        if ((tricks >= kTricks || searches >= kSearches) && seconds(now, stuck_ns) > kPause) tricks = searches = 0;
        if (tricks < kTricks && searches < kSearches) { ++tricks; ++searches; stuck_ns = 0; trick_goal = goal; turn.along(room, s.p, line.p, line.n); trace.manoeuvres = true; }
    }
    return Why::no_way;
}

void Planner::step(uint64_t now, const chair::PoseAt& pose, const chair::MapView& map, const chair::Tracks& tracks, const chair::Permit& permit, const Modes* modes, chair::Plan& out) {
    Inside& in = *in_;
    const uint64_t began = in.watch();
    in.trace = {};
    out = {};
    out.seq = ++in.seq; out.t_ns = now; out.epoch = pose.epoch; out.permit_seq = permit.seq; out.generation = permit.generation;
    State s;
    bool mapped = false, laned = false;
    Why why = in.begin(now, pose, map, tracks, permit, s, mapped);
    rest(s, mapped ? &in.room : nullptr, in.who.data(), in.n_who, out);         // first of all, and it stays if nothing better comes
    Bounds most;
    if (why == Why::none) {
        double wish = std::min(double(permit.v_max), in.lets);
        if (permit.command != Command::back_up && permit.command != Command::yield) in.backs = false;
        if (permit.command != Command::yield) in.yield_ns = 0;
        if (permit.command != Command::park) in.parks = false;
        switch (permit.command) {
            case Command::park: why = in.park(s, permit, out, laned, most); break;
            case Command::back_up: why = in.back(s, kBack, wish, out, laned, most); break;
            case Command::creep: why = in.go(now, s, permit, tracks, modes, std::min(wish, num::speed_creep), out, laned, most); break;
            case Command::slow: why = in.go(now, s, permit, tracks, modes, std::min(wish, num::speed_slow), out, laned, most); break;
            case Command::yield: {              // aside if that is free, else a little back
                wish = std::min(wish, num::speed_slow);
                if (!in.backs) why = in.go(now, s, permit, tracks, modes, wish, out, laned, most);
                if (in.backs || in.makes_room(now, s, why)) why = in.back(s, kBack / 2, wish, out, laned, most);
                break;
            }
            case Command::go: case Command::detour: case Command::follow: why = in.go(now, s, permit, tracks, modes, wish, out, laned, most); break;
            default: why = Why::asked;          // a number that is no command
        }
    }
    const auto spent = [&] { return 1e-6 * double(in.watch() - began); };
    in.trace.guess_ms = float(spent());
    if (why == Why::none && out.n_way && laned) {
        if (in.set.solve && in.solver.ready()) {
            const uint64_t t = in.watch();
            const auto r = in.solver.improve(s, in.lane.dir, most, in.room, in.who.data(), in.n_who, out);
            in.trace.solved = r == Solver::Result::good;
            in.trace.solver_status = in.solver.status(); in.trace.iterations = in.solver.iterations();
            in.trace.solver_ms = float(1e-6 * double(in.watch() - t));
        }
        if (std::abs(s.v) > 0.05) rest(s, in.lane, out);        // along the way that is driven
        out.result = chair::PlanResult::good;
    } else {
        out.n_way = 0;
        out.result = why == Why::no_room ? chair::PlanResult::fail : chair::PlanResult::stop;
        if (why == Why::none) why = Why::no_way;
    }
    out.solve_ms = float(spent());
    in.trace.why = why;
}

void Planner::guard_lets(float v_max) { in_->lets = v_max > 0 ? std::min(double(v_max), num::speed_max) : num::speed_slow; }

void Planner::too_late(chair::Plan& out) {
    out.n_way = 0; out.result = chair::PlanResult::late;
    in_->trace.why = Why::late;
}

}  // namespace planner
