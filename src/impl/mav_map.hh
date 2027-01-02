// mav_map.hh: the connector's enums (system.mavlink) -> the arbiter's own (wc/mav_names.hh), name by name. A value this file
// does not name is one the arbiter does not know: OTHER, UNKNOWN, or the one that does not let the chair drive.
#pragma once
#include "system/mavlink/mavlink.pb.h"
#include "wc/mav_names.hh"

namespace ara::wc {

inline ::wc::mav::Ev event_of(system_mavlink_MavEventKind k) {
    using E = ::wc::mav::Ev;
    switch (k) {
#define CHARIOT_EV(name) case system_mavlink_MavEventKind_MavEventKind_MAV_EV_##name: return E::name
        CHARIOT_EV(LINK_SYNC); CHARIOT_EV(LINK_UP); CHARIOT_EV(LINK_STALE); CHARIOT_EV(LINK_DOWN); CHARIOT_EV(CMD_HOLD);
        CHARIOT_EV(YIELD_MODE); CHARIOT_EV(YIELD_DISARMED); CHARIOT_EV(YIELD_STICKS); CHARIOT_EV(ESTOP); CHARIOT_EV(STATUSTEXT);
        CHARIOT_EV(DATA_STALE); CHARIOT_EV(ENGAGE_FAILED); CHARIOT_EV(REPLY); CHARIOT_EV(CONDITION_LOST); CHARIOT_EV(RELEASE_NEEDED);
#undef CHARIOT_EV
        default: return E::OTHER;
    }
}
inline ::wc::mav::Link link_of(system_mavlink_MavLinkState l) {
    switch (l) {
        case system_mavlink_MavLinkState_MavLinkState_MAV_LINK_SYNC: return ::wc::mav::Link::SYNC;
        case system_mavlink_MavLinkState_MavLinkState_MAV_LINK_UP: return ::wc::mav::Link::UP;
        case system_mavlink_MavLinkState_MavLinkState_MAV_LINK_STALE: return ::wc::mav::Link::STALE;
        default: return ::wc::mav::Link::DOWN;
    }
}
inline ::wc::mav::Drive drive_of(system_mavlink_MavDriveState d) {
    switch (d) {
        case system_mavlink_MavDriveState_MavDriveState_MAV_DRIVE_ENGAGING: return ::wc::mav::Drive::ENGAGING;
        case system_mavlink_MavDriveState_MavDriveState_MAV_DRIVE_ACTIVE: return ::wc::mav::Drive::ACTIVE;
        case system_mavlink_MavDriveState_MavDriveState_MAV_DRIVE_ZEROING: return ::wc::mav::Drive::ZEROING;
        case system_mavlink_MavDriveState_MavDriveState_MAV_DRIVE_YIELDED: return ::wc::mav::Drive::YIELDED;
        case system_mavlink_MavDriveState_MavDriveState_MAV_DRIVE_ESTOP: return ::wc::mav::Drive::ESTOP;
        default: return ::wc::mav::Drive::IDLE;
    }
}
inline ::wc::mav::Brake brake_of(system_mavlink_MavBrake b) {
    switch (b) {
        case system_mavlink_MavBrake_MavBrake_MAV_BRAKE_SET: return ::wc::mav::Brake::SET;
        case system_mavlink_MavBrake_MavBrake_MAV_BRAKE_RELEASED: return ::wc::mav::Brake::RELEASED;
        default: return ::wc::mav::Brake::UNKNOWN;
    }
}

}  // namespace ara::wc
