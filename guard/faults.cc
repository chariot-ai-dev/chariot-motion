#include "guard/faults.hh"

#include <cmath>
#include <limits>

namespace guard {
namespace num = chair::num;

const char* to_string(Fault f) {
    switch (f) {
        case Fault::none: return "none"; case Fault::pose: return "no pose"; case Fault::map: return "no ground map"; case Fault::tracks: return "no track list";
        case Fault::camera_old: return "a view is old"; case Fault::camera_lost: return "a camera is lost"; case Fault::all_cameras: return "no camera";
        case Fault::way_unseen: return "the way is not seen";
    }
    return "?";
}

Cap FaultHandler::step(uint64_t now, const chair::PoseAt& pose, uint64_t map_ns, uint32_t map_epoch, const Views& views, uint64_t tracks_ns,
                       uint32_t tracks_epoch, float v, float w) {
    constexpr double never = std::numeric_limits<double>::infinity();
    const auto age = [&](uint64_t t) { return !t || t > now + 20'000'000ull ? never : t > now ? 0.0 : double(now - t) * 1e-9; };
    Fault stop = Fault::none, slow = Fault::none;

    std::array<double, 12> old{};
    const uint32_t n = views.n <= old.size() ? views.n : 0;              // more than there can be is nonsense: none
    uint32_t cameras = 0, alive = 0;                                     // bits; 32 and more are not ours
    for (uint32_t i = 0; i < n; ++i) {
        const auto& s = views.v[i];
        const bool sane = std::isfinite(s.yaw) && s.half_fov > 0 && s.half_fov <= float(chair::kPi) && s.camera < 32;
        old[i] = sane ? age(s.t_ns) : never;
        // The mapper says "not ok" for two things: the camera is reported lost, or its picture is older than the mapper's own limit. Only the first
        // is a lost camera. They are told apart by the age: not ok with a picture younger than the smallest of those limits is lost; not ok with an
        // older one is old, which slows the chair, and view_age_stop says when that camera no longer counts.
        const bool lost = !s.ok && old[i] <= num::view_age_front;
        if (s.camera < 32) { cameras |= 1u << s.camera; if (!lost && old[i] <= num::view_age_stop) alive |= 1u << s.camera; }
        const double heading = v < 0 ? chair::kPi : 0.0;
        const double limit = std::fabs(chair::wrap(double(s.yaw) - heading)) < chair::kPi / 3 ? num::view_age_front : num::view_age_other;
        if (!s.ok || !(old[i] <= limit)) slow = Fault::camera_old;
    }
    if (alive != cameras) slow = Fault::camera_lost;
    const auto seen = [&](double bearing) {
        for (uint32_t i = 0; i < n; ++i)
            if (old[i] <= num::view_age_stop && std::fabs(chair::wrap(bearing - double(views.v[i].yaw))) <= double(views.v[i].half_fov)) return true;
        return false;
    };
    if (!std::isfinite(v) || !std::isfinite(w)) stop = Fault::way_unseen;
    else if (std::fabs(v) > 1e-3 || std::fabs(w) > 1e-3) {
        const double to = v < 0 ? chair::kPi : 0.0, side = w > 0 ? 1 : w < 0 ? -1 : 0;
        bool all = true;
        if (std::fabs(v) > 1e-3) for (double d : {-1.0, 0.0, 1.0}) all = all && seen(to + d * double(s_.cone));
        // a corner swings to the side it turns to: the front one, and going back or standing the tail the other way
        if (std::fabs(w) > 0.3) all = all && seen(v < 0 ? to - side * 0.9 : side * 0.9);
        if (!all) stop = Fault::way_unseen;
    }
    if (!alive) stop = Fault::all_cameras;
    if (!(age(tracks_ns) <= num::view_age_stop) || tracks_epoch != pose.epoch) stop = Fault::tracks;
    if (!(age(map_ns) <= num::view_age_stop) || map_epoch != pose.epoch) stop = Fault::map;
    if (!(age(pose.t_ns) <= num::pose_age_max)) stop = Fault::pose;

    Cap c;
    if (stop != Fault::none) {
        if (!bad_ns_) bad_ns_ = now;
        // What view_age_stop has made old already is over. The rest may be one late message: stop now, hand over when it lasts.
        // Who makes the map may be started again: that gets longer.
        const double lasts = stop == Fault::map ? double(s_.map_gone) : num::view_age_stop;
        const bool over = stop == Fault::all_cameras || stop == Fault::way_unseen || double(now - bad_ns_) * 1e-9 >= lasts;
        if (over && latched_ == Fault::none) latched_ = stop;
    } else bad_ns_ = 0;
    if (latched_ != Fault::none) { c.fault = latched_; c.hand_over = true; return c; }
    if (stop != Fault::none) { c.fault = stop; return c; }
    if (slow != Fault::none) { slow_ = slow; slow_ns_ = now; }
    else if (slow_ns_ && double(now - slow_ns_) * 1e-9 >= double(s_.calm)) slow_ = Fault::none, slow_ns_ = 0;
    c.fault = slow_; c.v = float(slow_ == Fault::none ? num::speed_max : num::speed_slow);
    return c;
}

}  // namespace guard
