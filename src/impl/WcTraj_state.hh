#pragma once
#include "ara/rds/stream.h"

#include <atomic>
#include <memory>
#include <string>

#include "spr/spr_frame.hh"
#include "wc/wc_core.hh"
#include "wc/wc_grid.hh"

namespace ara::wc {
struct WcTrajState {
    ::wc::TrajGenParams base;                 // the parameters; a Start overrides profile / v / radius / length
    std::unique_ptr<::wc::TrajGen> gen;
    double period_s = 0.1, next_plan = 0;
    bool have_ego = false; ::nina_control::Pose ego; double ego_t = 0;
    unsigned seq = 0;
    // the stop on perception
    bool grid_on = false;
    ::wc::SafetyLimits box;                   // not valid(): no driving
    ::wc::GridParams gp;
    std::unique_ptr<::wc::GridMemory> grid;
    ::wc::EgoHistory history;
    std::unique_ptr<::ara::rds::StreamReader> reader;
    std::unique_ptr<::ara::spr::frame::Pairer> pairer;
    std::atomic<bool> pending{false};
    uint64_t spr_frames = 0, spr_no_pose = 0, stops = 0;
    ::wc::GridStop last_stop;
};
}  // namespace ara::wc
