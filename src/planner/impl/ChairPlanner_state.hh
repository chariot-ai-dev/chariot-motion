#pragma once
#include <cstdint>
#include <memory>
#include <vector>

#include "ground/map_shelf.hh"
#include "planner/planner.hh"

namespace ara::planner {
struct ChairPlannerState {
    std::unique_ptr<::planner::Planner> core;              // some MB: made in init()
    ::chair::PoseAt pose;                                  // the newest of everything
    ::chair::MapView map;                                  // points into `cells`
    ::chair::Tracks tracks;
    ::chair::Permit permit;
    ::chair::Plan plan;
    std::unique_ptr<::ground::MapReader> shelf = std::make_unique<::ground::MapReader>();
    std::vector<uint8_t> cells = std::vector<uint8_t>(::ground::shelf::kBytes), next = cells;
    uint32_t maps_lost = 0;
    int shown = -1;                                        // the reason that was written to the log last
};
}  // namespace ara::planner
