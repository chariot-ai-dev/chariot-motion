#pragma once
#include <memory>

#include "wc/wc_core.hh"

namespace ara::wc {
struct WcArbiterState {
    std::unique_ptr<::wc::Arbiter> arb;
    uint32_t cmd_seq = 0;
    uint64_t forwarded = 0, last_mode_ms = 0;
    int last_mode = -1;
};
}  // namespace ara::wc
