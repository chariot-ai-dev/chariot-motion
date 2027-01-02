// The connector's events by name: the arbiter's list and the contract's are the same numbers, and a new one is not taken for an old.
#include "src/impl/mav_map.hh"

#include "test/check.hh"

using namespace ara::wc;
using ::wc::mav::Ev;

TEST(every_event_of_the_contract) {
    int known = 0;
    for (int i = _system_mavlink_MavEventKind_MIN; i <= _system_mavlink_MavEventKind_MAX; ++i) {
        const Ev e = event_of(static_cast<system_mavlink_MavEventKind>(i));
        if (e != Ev::OTHER) { ++known; CHECK_EQ(int(e), i); }
    }
    CHECK_EQ(known, 15);
    CHECK(event_of(static_cast<system_mavlink_MavEventKind>(99)) == Ev::OTHER);
}

TEST(what_is_not_known_does_not_let_it_drive) {
    CHECK(link_of(static_cast<system_mavlink_MavLinkState>(77)) == ::wc::mav::Link::DOWN);
    CHECK(drive_of(static_cast<system_mavlink_MavDriveState>(77)) == ::wc::mav::Drive::IDLE);
    CHECK(brake_of(static_cast<system_mavlink_MavBrake>(77)) == ::wc::mav::Brake::UNKNOWN);
    for (int i = 0; i <= 5; ++i) CHECK_EQ(int(drive_of(static_cast<system_mavlink_MavDriveState>(i))), i);
    for (int i = 0; i <= 3; ++i) CHECK_EQ(int(link_of(static_cast<system_mavlink_MavLinkState>(i))), i);
    for (int i = 0; i <= 2; ++i) CHECK_EQ(int(brake_of(static_cast<system_mavlink_MavBrake>(i))), i);
}

CHECK_MAIN()
