// The runtime keeps one handler for a message type in a node, the one registered last: a type that comes to a node both as a call and
// as a feed leaves the caller without an answer. The generated nodes are read, the arguments.
#include <fstream>
#include <iterator>
#include <regex>
#include <set>
#include <string>
#include <vector>

#include "test/check.hh"

namespace {
std::vector<std::string> g_files;
std::set<std::string> taken(const std::string& code, const char* how) {
    std::set<std::string> s; const std::regex one(std::string("\\b") + how + R"(\(\s*const\s+(\w+)\s*&)");
    for (std::sregex_iterator m(code.begin(), code.end(), one), end; m != end; ++m) s.insert((*m)[1]);
    return s;
}
int both(const std::string& code) { int n = 0; const auto casts = taken(code, "handle_cast"); for (const auto& t : taken(code, "handle_call")) if (casts.count(t)) { ++n; std::printf("  call and feed: %s\n", t.c_str()); } return n; }
}  // namespace

TEST(no_message_is_a_call_and_a_feed_of_the_same_node) {
    size_t calls = 0; CHECK(!g_files.empty());
    for (const auto& f : g_files) { std::ifstream in(f); CHECK(bool(in)); const std::string code{std::istreambuf_iterator<char>(in), {}}; calls += taken(code, "handle_call").size(); CHECK_EQ(both(code), 0); }
    CHECK(calls > 0);                                                    // else it has read nothing
}

TEST(it_would_be_found) { CHECK_EQ(both("void handle_cast(const A& m, S& s); R handle_call(const A& q, S& s); void handle_cast(const B& m, S&);"), 1); }

int main(int argc, char** argv) {
    for (int i = 1; i < argc; ++i) g_files.push_back(argv[i]);
    return check::run();
}
