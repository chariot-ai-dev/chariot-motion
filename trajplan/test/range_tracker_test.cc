// range_tracker_test: trajplan::RangeTracker (the range channel).
#include <cmath>
#include <cstdio>
#include <random>

#include "trajplan/range_tracker.hh"

using namespace trajplan;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { ++fails; std::printf("FAIL line %d: ", __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); } } while (0)

// an observation of a map point (mx, my) from the ego at (ex, ey, eh), origin = the left camera (0.36, 0.28)
static RangeObs obs_of(double mx, double my, double ex, double ey, double eh, double scale, double var_r, uint32_t conf,
                       ClassGroup g, RangeSector sec, uint32_t id = 0) {
    RangeObs o;
    const double dx = mx - ex, dy = my - ey;
    const double bx = dx * std::cos(eh) + dy * std::sin(eh), by = -dx * std::sin(eh) + dy * std::cos(eh);
    o.ox = 0.36; o.oy = 0.28;
    const double r = std::hypot(bx - o.ox, by - o.oy) * scale, b = std::atan2(by - o.oy, bx - o.ox);
    o.px = o.ox + r * std::cos(b); o.py = o.oy + r * std::sin(b); o.range = r;
    o.var_range = var_r; o.var_bearing = 1e-5; o.confidence = conf; o.group = g; o.sector = sec; o.object_id = id;
    return o;
}

// a mono range's variance: sigma = 0.25 of the range (STEREO-CONSUMER.md: mono's level)
static double MV(double r) { return (0.25 * r) * (0.25 * r); }

int main() {
    // 1. GT: a static box 3 m ahead, the ego driving at 1 m/s: one confirmed track, at the box
    {
        RangeTracker t;
        for (int k = 0; k < 20; ++k) {
            const double tt = 0.2 * k, ex = 0.2 * k;
            RangeSetIn s{RangeSource::GT, tt, ex, 0, 0, {obs_of(5.0, 0.0, ex, 0, 0, 1, 0, 255, ClassGroup::STATIC, RangeSector::INSIDE, 7)}};
            t.update(s);
        }
        CHECK(t.tracks().size() == 1 && t.tracks()[0].confirmed, "GT: %zu tracks", t.tracks().size());
        const auto& tr = t.tracks()[0];
        CHECK(std::hypot(tr.x[0] - 5.0, tr.x[1]) < 0.02 && std::hypot(tr.x[2], tr.x[3]) < 0.05, "GT box at %.3f %.3f v %.3f",
              tr.x[0], tr.x[1], std::hypot(tr.x[2], tr.x[3]));
    }
    // 2. STEREO: a person crossing at 1 m/s, 2 cm noise at 5 Hz: one track, velocity ~1 m/s left
    {
        RangeTracker t;
        std::mt19937 rng(3); std::normal_distribution<double> n(0, 0.02);
        for (int k = 0; k < 25; ++k) {
            const double tt = 0.2 * k, my = -1.5 + 0.2 * k;
            auto o = obs_of(4.0 + n(rng), my + n(rng), 0, 0, 0, 1, 0.0004, 230, ClassGroup::PERSON, RangeSector::INSIDE);
            t.update({RangeSource::STEREO, tt, 0, 0, 0, {o}});
        }
        CHECK(t.tracks().size() == 1, "stereo person: %zu tracks", t.tracks().size());
        const auto& tr = t.tracks()[0];
        CHECK(tr.confirmed && std::fabs(tr.x[3] - 1.0) < 0.15 && std::fabs(tr.x[2]) < 0.15, "person v %.3f %.3f", tr.x[2], tr.x[3]);
    }
    // 3. association: two objects 1.5 m apart stay two tracks; a VEHICLE observation at a person's place is a new track
    {
        RangeTracker t;
        for (int k = 0; k < 5; ++k)
            t.update({RangeSource::STEREO, 0.2 * k, 0, 0, 0,
                      {obs_of(3.0, 0.75, 0, 0, 0, 1, 0.0004, 230, ClassGroup::PERSON, RangeSector::INSIDE),
                       obs_of(3.0, -0.75, 0, 0, 0, 1, 0.0004, 230, ClassGroup::STATIC, RangeSector::INSIDE)}});
        CHECK(t.tracks().size() == 2, "two objects: %zu tracks", t.tracks().size());
        t.update({RangeSource::STEREO, 1.0, 0, 0, 0, {obs_of(3.0, 0.75, 0, 0, 0, 1, 0.0004, 230, ClassGroup::VEHICLE, RangeSector::INSIDE)}});
        CHECK(t.tracks().size() == 3, "vehicle != person: %zu tracks", t.tracks().size());
    }
    // 4. misses only where stereo could see: a box that vanishes INSIDE the sector is dropped; one beside the chair
    //    (outside the sector) is kept on prediction
    {
        RangeTracker t;
        for (int k = 0; k < 3; ++k)
            t.update({RangeSource::STEREO, 0.2 * k, 0, 0, 0,
                      {obs_of(3.0, 0.0, 0, 0, 0, 1, 0.0004, 230, ClassGroup::STATIC, RangeSector::INSIDE),
                       obs_of(0.6, 1.5, 0, 0, 0, 1, 0.0004, 230, ClassGroup::STATIC, RangeSector::EDGE)}});
        CHECK(t.tracks().size() == 2, "miss setup: %zu", t.tracks().size());
        for (int k = 3; k < 15; ++k) t.update({RangeSource::STEREO, 0.2 * k, 0, 0, 0, {}});
        CHECK(t.tracks().size() == 1 && std::fabs(t.tracks()[0].x[1] - 1.5) < 0.05, "after misses: %zu tracks (the side one kept)",
              t.tracks().size());
    }
    // 5. the MONO SCALE: a person seen by both (mono reads 1.3x far), then stereo stops: the mono-only updates keep the
    //    stereo fix (range / 1.3), the group's scale is learnt, a new mono-only track starts from it
    {
        RangeTracker t;
        for (int k = 0; k < 30; ++k) {
            const double tt = 0.2 * k;
            t.update({RangeSource::STEREO, tt, 0, 0, 0, {obs_of(3.0, 0.3, 0, 0, 0, 1, 0.0004, 230, ClassGroup::PERSON, RangeSector::INSIDE)}});
            t.update({RangeSource::MONO, tt, 0, 0, 0, {obs_of(3.0, 0.3, 0, 0, 0, 1.3, MV(3.9), 200, ClassGroup::PERSON, RangeSector::UNSET)}});
        }
        CHECK(t.tracks().size() == 1, "scale: %zu tracks", t.tracks().size());
        CHECK(std::fabs(t.tracks()[0].scale - 1.3) < 0.03, "track scale %.3f", t.tracks()[0].scale);
        CHECK(std::fabs(t.group_scale(ClassGroup::PERSON) - 1.3) < 0.05, "group scale %.3f", t.group_scale(ClassGroup::PERSON));
        for (int k = 30; k < 40; ++k)   // stereo gone (the sector exit): mono only
            t.update({RangeSource::MONO, 0.2 * k, 0, 0, 0, {obs_of(3.0, 0.3, 0, 0, 0, 1.3, MV(3.9), 200, ClassGroup::PERSON, RangeSector::UNSET)}});
        CHECK(std::hypot(t.tracks()[0].x[0] - 3.0, t.tracks()[0].x[1] - 0.3) < 0.1, "mono-only keeps the fix: %.3f %.3f",
              t.tracks()[0].x[0], t.tracks()[0].x[1]);
        t.update({RangeSource::MONO, 8.0, 0, 0, 0, {obs_of(5.0, -2.0, 0, 0, 0, 1.3, MV(7.0), 200, ClassGroup::PERSON, RangeSector::UNSET)}});
        const RangeTrack* nt = nullptr;
        for (const auto& tr : t.tracks()) if (std::fabs(tr.x[1] + 2.0) < 0.3) nt = &tr;
        CHECK(nt && std::fabs(nt->scale - t.group_scale(ClassGroup::PERSON)) < 1e-9 && std::fabs(nt->x[0] - 5.0) < 0.2,
              "new mono track from the group scale");
    }
    // 6. the scale is bounded (0.6 .. 1.6) and learnt only from INSIDE stereo (EDGE: not)
    {
        RangeTracker t;
        for (int k = 0; k < 30; ++k) {
            t.update({RangeSource::STEREO, 0.2 * k, 0, 0, 0, {obs_of(3.0, 0, 0, 0, 0, 1, 0.0004, 230, ClassGroup::STATIC, RangeSector::INSIDE)}});
            t.update({RangeSource::MONO, 0.2 * k, 0, 0, 0, {obs_of(3.0, 0, 0, 0, 0, 2.5, MV(7.5), 200, ClassGroup::STATIC, RangeSector::UNSET)}});
        }
        CHECK(t.tracks().size() >= 1 && t.tracks()[0].scale <= 1.6 + 1e-9, "bounded scale %.3f", t.tracks()[0].scale);
        RangeTracker e;
        for (int k = 0; k < 30; ++k) {
            e.update({RangeSource::STEREO, 0.2 * k, 0, 0, 0, {obs_of(3.0, 0, 0, 0, 0, 1, 0.0004, 230, ClassGroup::STATIC, RangeSector::EDGE)}});
            e.update({RangeSource::MONO, 0.2 * k, 0, 0, 0, {obs_of(3.0, 0, 0, 0, 0, 1.3, MV(3.9), 200, ClassGroup::STATIC, RangeSector::UNSET)}});
        }
        CHECK(std::fabs(e.group_scale(ClassGroup::STATIC) - 1.0) < 1e-9, "EDGE teaches no scale: %.3f", e.group_scale(ClassGroup::STATIC));
    }
    // 7. MONO birth: 2 hits in 3 sets confirm; 1 hit then silence drops
    {
        RangeTracker t;
        auto o = obs_of(4.0, 1.0, 0, 0, 0, 1, 0.01, 200, ClassGroup::PERSON, RangeSector::UNSET);
        t.update({RangeSource::MONO, 0.0, 0, 0, 0, {o}});
        CHECK(t.tracks().size() == 1 && !t.tracks()[0].confirmed, "mono tentative");
        t.update({RangeSource::MONO, 0.2, 0, 0, 0, {o}});
        CHECK(t.tracks().size() == 1 && t.tracks()[0].confirmed, "mono 2 hits confirm");
        RangeTracker u;
        u.update({RangeSource::MONO, 0.0, 0, 0, 0, {o}});
        for (int k = 1; k < 4; ++k) u.update({RangeSource::MONO, 0.2 * k, 0, 0, 0, {}});
        CHECK(u.tracks().empty(), "mono 1 hit then gone: %zu", u.tracks().size());
    }
    // 8. life on prediction: a mover unseen for > 1 s expires; a static one lives on (<= 15 s)
    {
        RangeTracker t;
        for (int k = 0; k < 10; ++k)
            t.update({RangeSource::GT, 0.2 * k, 0, 0, 0,
                      {obs_of(4.0, -1.0 + 0.2 * k, 0, 0, 0, 1, 0, 255, ClassGroup::PERSON, RangeSector::INSIDE, 1),
                       obs_of(6.0, 2.0, 0, 0, 0, 1, 0, 255, ClassGroup::STATIC, RangeSector::INSIDE, 2)}});
        t.predict_to(2.0 + 1.5, 0, 0);
        CHECK(t.tracks().size() == 1 && t.tracks()[0].group == ClassGroup::STATIC, "after 1.5 s: %zu tracks", t.tracks().size());
        t.predict_to(2.0 + 16.0, 0, 0);
        CHECK(t.tracks().empty(), "static after 16 s: %zu", t.tracks().size());
    }
    // 9. the trace: every update, birth, miss, drop
    {
        RangeTracker t; int rows = 0;
        t.trace = [&](const RangeTraceRow&) { ++rows; };
        t.update({RangeSource::GT, 0, 0, 0, 0, {obs_of(3.0, 0, 0, 0, 0, 1, 0, 255, ClassGroup::STATIC, RangeSector::INSIDE)}});
        t.update({RangeSource::GT, 0.2, 0, 0, 0, {obs_of(3.0, 0, 0, 0, 0, 1, 0, 255, ClassGroup::STATIC, RangeSector::INSIDE)}});
        CHECK(rows == 2, "trace rows %d", rows);
    }
    // 10. what goes to the planner (2026-11-22): a confirmed static track only with a stereo fix; a GT / MONO
    //     static one is in the grid already; a mover always; a tentative one only near
    {
        RangeTrack tr; tr.pe = 0.9; tr.confirmed = true;
        CHECK(!adds_obstacle(tr, 3.0, 2.5), "GT/MONO static: not added");
        tr.last_stereo = 1.0;
        CHECK(adds_obstacle(tr, 3.0, 2.5), "stereo-confirmed static: added");
        RangeTrack mv; mv.pe = 0.9; mv.confirmed = true; mv.x = {3, 0, 1.0, 0};
        CHECK(adds_obstacle(mv, 3.0, 2.5), "mover: added");
        RangeTrack te; te.pe = 0.3; te.confirmed = false;
        CHECK(adds_obstacle(te, 2.0, 2.5) && !adds_obstacle(te, 3.0, 2.5), "tentative: only near");
        te.pe = 0.1;
        CHECK(!adds_obstacle(te, 1.0, 2.5), "P_e < 0.2: never");
        // the grid agrees (an occupied cell within 0.15 + 2 sigma): the stereo static is not added; it disagrees: added
        tr.x = {3.0, 0.0, 0, 0}; tr.P.fill(0); tr.P[0] = tr.P[5] = 0.0001;   // sigma 0.01
        auto near_cell = [](double, double) { return 0.10; };
        auto far_cell = [](double, double) { return 0.50; };
        CHECK(!adds_obstacle(tr, 3.0, 2.5, 0.3, near_cell), "stereo static the grid has: not added");
        CHECK(adds_obstacle(tr, 3.0, 2.5, 0.3, far_cell), "stereo static the grid lacks: added");
        CHECK(adds_obstacle(mv, 3.0, 2.5, 0.3, near_cell), "a mover: added whatever the grid");
    }
    std::printf("range_tracker_test: %s\n", fails ? "FAIL" : "PASS");
    return fails ? 1 : 0;
}
