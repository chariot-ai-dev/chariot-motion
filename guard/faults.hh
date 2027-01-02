// faults.hh: the one place where a missing camera, map, pose or track list becomes "slower" or "stop" (CH-DES-010,
// CH-REQ-13). Pure. In: the age of each view of the ground map (system.drive ViewAge) and of the rest. Out: a cap on the
// speed, why, and whether the chair must be handed to a person.
#pragma once
#include <array>
#include <cstdint>

#include "chair/chair.hh"
#include "chair/numbers.hh"

namespace guard {

// system.drive's ViewAge as a plain value.
struct ViewSeen { uint32_t camera = 0; float yaw = 0, half_fov = 0; uint64_t t_ns = 0; bool ok = false; };
struct Views { uint32_t n = 0; std::array<ViewSeen, 12> v{}; };

enum class Fault : uint8_t { none, pose, map, tracks, camera_old, camera_lost, all_cameras, way_unseen };
const char* to_string(Fault);

struct Cap {
    float v = 0;                           // m/s, 0: stop. Never above speed_max
    Fault fault = Fault::none;             // the worst one now, or the one that latched
    bool hand_over = false;                // latched: the chair stands until start() (a person set it going again)
    chair::Reason reason() const {
        switch (fault) {
            case Fault::none: return chair::Reason::none;
            case Fault::pose: return chair::Reason::no_pose;
            case Fault::map: return chair::Reason::no_map;
            case Fault::tracks: return chair::Reason::no_tracks;
            default: return chair::Reason::fault;                        // a camera, or a way that none of them sees
        }
    }
};

struct FaultSettings {
    float calm = 0.5f;                     // s without a fault before the speed comes back: a view at its limit does not flicker
    float map_gone = 4.0f;                 // s without a map before a person must take over: it stands from the first moment on
    float cone = 0.35f;                    // rad to each side of the way that must be seen, too
};

class FaultHandler {
public:
    explicit FaultHandler(const FaultSettings& s = {}) : s_(s) {}
    // v, w: where it wants to go. A standing chair needs no view of a way, but does not set off without one: ask with the
    // command that is wished for, not with the one that was cut.
    Cap step(uint64_t now_ns, const chair::PoseAt&, uint64_t map_ns, uint32_t map_epoch, const Views&, uint64_t tracks_ns, uint32_t tracks_epoch,
             float v, float w);
    void start() { latched_ = Fault::none; bad_ns_ = 0; }      // not slow_ns_: what is slow would stay slow without it

private:
    FaultSettings s_;
    Fault latched_ = Fault::none, slow_ = Fault::none;
    uint64_t bad_ns_ = 0, slow_ns_ = 0;    // since when it stops for a fault; when it last had to be slow
};

}  // namespace guard
