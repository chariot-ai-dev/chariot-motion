// check.hh: a minimal test harness (no dependency): TEST(name) { CHECK(...); } and a main().
#pragma once
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

namespace check {
struct Case { const char* name; std::function<void()> fn; };
inline std::vector<Case>& cases() { static std::vector<Case> c; return c; }
inline int& failures() { static int f = 0; return f; }
struct Reg { Reg(const char* n, std::function<void()> f) { cases().push_back({n, std::move(f)}); } };
inline int run() {
    std::setvbuf(stdout, nullptr, _IONBF, 0);
    for (auto& c : cases()) { const int before = failures(); c.fn(); std::printf("%s %s\n", failures() == before ? "ok  " : "FAIL", c.name); }
    std::printf("%zu tests, %d failures\n", cases().size(), failures());
    return failures() ? 1 : 0;
}
}  // namespace check

#define TEST(name) static void test_##name(); static check::Reg reg_##name(#name, test_##name); \
    static void test_##name()
#define CHECK(cond) do { if (!(cond)) { ++check::failures(); \
    std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); } } while (0)
#define CHECK_EQ(a, b) do { auto va_ = (a); auto vb_ = (b); if (!(va_ == vb_)) { ++check::failures(); \
    std::printf("  FAIL %s:%d: %s == %s (%s vs %s)\n", __FILE__, __LINE__, #a, #b, \
    std::to_string(va_).c_str(), std::to_string(vb_).c_str()); } } while (0)
#define CHECK_NEAR(a, b, eps) do { double va_ = (a), vb_ = (b); if (!(va_ - vb_ < (eps) && vb_ - va_ < (eps))) { \
    ++check::failures(); std::printf("  FAIL %s:%d: %s ~ %s (%g vs %g)\n", __FILE__, __LINE__, #a, #b, va_, vb_); } } while (0)
// Bazel may run a test in parts (shard_count): each takes every n-th case. Without that, all of them.
namespace check {
inline int setting(const char* name, int otherwise) { const char* v = std::getenv(name); return v && *v ? std::atoi(v) : otherwise; }
inline std::vector<Case> share() {
    const int n = setting("TEST_TOTAL_SHARDS", 1), me = setting("TEST_SHARD_INDEX", 0);
    if (const char* f = std::getenv("TEST_SHARD_STATUS_FILE")) if (std::FILE* h = std::fopen(f, "w")) std::fclose(h);      // says that it can
    std::vector<Case> mine;
    for (size_t i = 0; i < cases().size(); ++i) if (n < 2 || int(i) % n == me) mine.push_back(cases()[i]);
    return mine;
}
}  // namespace check
#define CHECK_MAIN() int main() { std::setvbuf(stdout, nullptr, _IONBF, 0); const auto mine = check::share(); for (auto& c : mine) { int before = check::failures(); c.fn(); \
    std::printf("%s %s\n", check::failures() == before ? "ok  " : "FAIL", c.name); } \
    std::printf("%zu tests, %d failures\n", mine.size(), check::failures()); \
    return check::failures() ? 1 : 0; }
