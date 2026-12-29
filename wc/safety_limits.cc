#include "wc/safety_limits.hh"

#include <cmath>
#include <fstream>

#include "nlohmann/json.hpp"

namespace wc {

bool SafetyLimits::valid() const {
    for (double d : {front, rear, side, body_front, body_rear, body_side})
        if (!std::isfinite(d) || d <= 0 || d > 3.0) return false;      // no chair is 3 m from its axle: a wrong unit
    return body_front <= front && body_rear <= rear && body_side <= side;
}

bool load_safety_limits(const std::string& path, SafetyLimits* out, std::string* why) {
    *out = {};
    std::ifstream f(path);
    if (!f) { *why = "cannot read " + path; return false; }
    SafetyLimits l;
    try {
        const auto j = nlohmann::json::parse(f);
        if (j.at("frame").get<std::string>().rfind("base_link", 0) != 0) { *why = path + ": the frame is not base_link"; return false; }
        const auto& d = j.at("driving");
        const auto& m = j.at("margin_m").at("over_outline");
        l.front = d.at("front_m").get<double>(); l.rear = d.at("rear_m").get<double>(); l.side = d.at("side_m").get<double>();
        l.body_front = l.front - m.at("front").get<double>();
        l.body_rear = l.rear - m.at("rear").get<double>();
        l.body_side = l.side - m.at("side").get<double>();
    } catch (const std::exception& e) { *why = path + ": " + e.what(); return false; }
    if (!l.valid()) { *why = path + ": the values are not a box around the chair"; return false; }
    *out = l;
    return true;
}

}  // namespace wc
