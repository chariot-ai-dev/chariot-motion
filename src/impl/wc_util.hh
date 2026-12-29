// wc_util.hh: small helpers shared by the wc nodes' handlers.
#pragma once
#include <chrono>
#include <cstdio>

namespace ara::wc {
inline uint64_t mono_ms() {
    using namespace std::chrono;
    return duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
}
template <size_t N> void put(char (&dst)[N], const char* src) { std::snprintf(dst, N, "%s", src ? src : ""); }
}  // namespace ara::wc
