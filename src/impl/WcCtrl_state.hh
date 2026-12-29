#pragma once
#include <memory>

#include "wc/wc_core.hh"

namespace ara::wc {
struct WcCtrlState {
    std::unique_ptr<::wc::WcControl> ctl;
    double wheelbase = 0.6;
    uint32_t seq = 0;
};
}  // namespace ara::wc
