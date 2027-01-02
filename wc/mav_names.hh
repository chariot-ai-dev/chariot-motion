// mav_names.hh: the vehicle connector's states and events as the arbiter reads them, in plain C++ (no Theia, no
// protobuf). The numbers are those of system.mavlink in chariot-contracts (MavLinkState, MavDriveState, MavEventKind).
#pragma once
#include <cstdint>

namespace wc::mav {

// ArduRover's mode numbers (MavState.mode)
enum RoverMode : uint32_t { MANUAL = 0, HOLD = 4, GUIDED = 15, INITIALISING = 16 };

enum class Link : uint8_t { DOWN = 0, SYNC = 1, UP = 2, STALE = 3 };
enum class Drive : uint8_t { IDLE = 0, ENGAGING = 1, ACTIVE = 2, ZEROING = 3, YIELDED = 4, ESTOP = 5 };

// the events the arbiter acts on, and its neighbours in the list
enum class Ev : uint8_t {
    LINK_SYNC = 0, LINK_UP = 1, LINK_STALE = 2, LINK_DOWN = 3,
    CMD_HOLD = 9, YIELD_MODE = 10, YIELD_DISARMED = 11, YIELD_STICKS = 12, ESTOP = 13,
    STATUSTEXT = 17, DATA_STALE = 19, ENGAGE_FAILED = 20, REPLY = 21, CONDITION_LOST = 23, RELEASE_NEEDED = 25,
    OTHER = 255,                                                     // one the arbiter does not act on, or does not know
};

// The controller's parking brake (MavState.parking_brake). It comes from status texts, which can get lost.
enum class Brake : uint8_t { UNKNOWN = 0, SET = 1, RELEASED = 2 };

inline const char* to_string(Link l) {
    switch (l) { case Link::DOWN: return "DOWN"; case Link::SYNC: return "SYNC"; case Link::UP: return "UP";
                 case Link::STALE: return "STALE"; }
    return "?";
}

}  // namespace wc::mav
