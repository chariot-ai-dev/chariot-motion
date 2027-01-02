#pragma once
#include <atomic>
#include <memory>
#include <vector>

#include "ground/map_shelf.hh"
#include "guard/chair_guard.hh"
#include "guard/engage.hh"

namespace ara::guard {
struct ChairGuardState {
    ::guard::ChairGuard core;
    ::guard::Engage engage;
    ::guard::Seen seen;                                    // the newest of everything; its map points into `cells`
    std::unique_ptr<::ground::MapReader> shelf = std::make_unique<::ground::MapReader>();
    std::vector<uint8_t> cells = std::vector<uint8_t>(::ground::shelf::kBytes), next = cells;
    ::chair::Stick stick; uint64_t stick_ms = 0;
    ::guard::Drives drives = ::guard::Drives::unknown; uint64_t mode_ms = 0;      // the arbiter's word, and when it came
    uint32_t seq = 0, maps_lost = 0;
    int shown = -1;                                        // the fault that was written to the log last
};
}  // namespace ara::guard
