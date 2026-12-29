#include "fault/drive_level.hh"

#include <cmath>
#include <fstream>

#include "nlohmann/json.hpp"

namespace fault {

namespace {
constexpr double kPi = 3.14159265358979323846;
uint64_t ms(const nlohmann::json& j, const char* key) {
    const auto& v = j.at(key);
    if (!v.is_number_unsigned()) throw std::runtime_error(std::string(key) + " is not a whole number >= 0");
    return v.get<uint64_t>();
}
bool read(const std::string& path, nlohmann::json* j, std::string* why) {
    std::ifstream f(path);
    if (!f) { *why = "cannot read " + path; return false; }
    try { *j = nlohmann::json::parse(f); } catch (const std::exception& e) { *why = path + ": " + e.what(); return false; }
    return true;
}
}  // namespace

const char* to_string(Level l) {
    return l == Level::NORMAL ? "NORMAL" : l == Level::DEFENSIVE ? "DEFENSIVE" : "STOP";
}

bool Table::valid() const {
    // an age limit is at least one tick and at most a few seconds: 0 or a wrong unit switches nothing off
    for (uint64_t a : {camera_max_age_ms, map_max_age_ms, odometry_max_age_ms, arbiter_max_age_ms, link_max_age_ms,
                       trajectory_slow_after_ms, trajectory_max_age_ms, command_max_age_ms, normal_again_after_ms})
        if (a < 50 || a > 10000) return false;
    return trajectory_slow_after_ms <= trajectory_max_age_ms && camera_max_lost >= 0 && map_refused_defensive >= 1 &&
           std::isfinite(camera_half_view) && camera_half_view > 0 && camera_half_view <= kPi / 2 &&
           std::isfinite(defensive_speed) && defensive_speed > 0.05 && defensive_speed <= 1.0 &&
           std::isfinite(defensive_gap) && defensive_gap > 0 && defensive_gap <= 5.0;
}

bool load_table(const std::string& path, Table* out, std::string* why) {
    *out = {};
    nlohmann::json j; Table t;
    if (!read(path, &j, why)) return false;
    try {
        t.camera_max_age_ms = ms(j.at("camera"), "max_age_ms");
        t.camera_max_lost = int(ms(j.at("camera"), "max_lost"));
        t.camera_half_view = j.at("camera").at("half_view_deg").get<double>() * kPi / 180;
        t.map_max_age_ms = ms(j.at("map"), "max_age_ms");
        t.map_refused_defensive = int(ms(j.at("map"), "refused_defensive"));
        t.odometry_max_age_ms = ms(j.at("odometry"), "max_age_ms");
        t.arbiter_max_age_ms = ms(j.at("arbiter"), "max_age_ms");
        t.link_max_age_ms = ms(j.at("link"), "max_age_ms");
        t.trajectory_slow_after_ms = ms(j.at("trajectory"), "slow_after_ms");
        t.trajectory_max_age_ms = ms(j.at("trajectory"), "max_age_ms");
        t.command_max_age_ms = ms(j.at("command"), "max_age_ms");
        t.defensive_speed = j.at("defensive").at("speed_mps").get<double>();
        t.defensive_gap = j.at("defensive").at("gap_m").get<double>();
        t.normal_again_after_ms = ms(j, "normal_again_after_ms");
    } catch (const std::exception& e) { *why = path + ": " + e.what(); return false; }
    if (!t.valid()) { *why = path + ": a value is out of its range"; return false; }
    *out = t;
    return true;
}

bool load_rig(const std::string& path, std::vector<Camera>* out, std::string* why) {
    out->clear();
    nlohmann::json j; std::vector<Camera> r;
    if (!read(path, &j, why)) return false;
    try {
        for (const auto& c : j.at("cameras")) {
            const auto& p = c.at("pose");
            r.push_back({c.at("name").get<std::string>(), p.at("x").get<double>(), p.at("y").get<double>(),
                         p.at("yaw_deg").get<double>() * kPi / 180});
        }
    } catch (const std::exception& e) { *why = path + ": " + e.what(); return false; }
    if (r.empty()) { *why = path + ": no camera"; return false; }
    *out = std::move(r);
    return true;
}

DriveLevel::DriveLevel(Table t, std::vector<Camera> rig, bool watch_map) : t_(t), watch_map_(watch_map) {
    for (auto& c : rig) { Cam k; k.c = std::move(c); cams_.push_back(std::move(k)); }
}

void DriveLevel::on_camera(const std::string& name, bool ok, uint64_t frame_ms) {
    for (auto& c : cams_) if (c.c.name == name) { c.ok = ok; take(c.frame, frame_ms); }
}
void DriveLevel::on_map(uint64_t frame_ms) { take(map_, frame_ms); refused_at_taken_ = refused_; }
void DriveLevel::on_map_refused(uint64_t total) {
    if (total < refused_) refused_at_taken_ = 0;               // the map restarted and counts from the beginning
    refused_ = total;
}
void DriveLevel::on_odometry(uint64_t t) { take(odometry_, t); }
void DriveLevel::on_arbiter(uint64_t t) { take(arbiter_, t); }
void DriveLevel::on_link(bool up, uint64_t t) { link_up_ = up; take(link_, t); }

bool DriveLevel::fresh(const Seen& s, uint64_t now, uint64_t limit) {
    return s.have && s.ms <= now + kAheadMs && now <= s.ms + limit;
}

bool DriveLevel::sees(const Camera& c, double x, double y) const {
    return std::fabs(std::remainder(std::atan2(y - c.y, x - c.x) - c.yaw, 2 * kPi)) <= t_.camera_half_view;
}

bool DriveLevel::only_lost_camera_sees(double x, double y) const {
    bool lost = false;
    for (const auto& c : cams_) {
        if (!sees(c.c, x, y)) continue;
        if (c.works) return false;
        lost = true;
    }
    return lost;
}

Level DriveLevel::judge(uint64_t now, std::string* why) {
    if (!t_.valid()) { *why = "no fault table"; return Level::STOP; }
    std::string lost; int n = 0; bool ahead = cams_.empty();
    for (auto& c : cams_) {
        c.works = c.ok && fresh(c.frame, now, t_.camera_max_age_ms);
        if (!c.works) { lost += (n++ ? ", " : "") + c.c.name; continue; }
        // the direction of travel: straight ahead, from the camera itself (there is no reverse)
        ahead = ahead || std::fabs(std::remainder(c.c.yaw, 2 * kPi)) <= t_.camera_half_view;
    }
    if (!fresh(odometry_, now, t_.odometry_max_age_ms)) { *why = "pose lost"; return Level::STOP; }
    if (watch_map_ && !fresh(map_, now, t_.map_max_age_ms)) { *why = "map has no new frame"; return Level::STOP; }
    if (!fresh(arbiter_, now, t_.arbiter_max_age_ms)) { *why = "arbiter lost"; return Level::STOP; }
    if (!link_up_ || !fresh(link_, now, t_.link_max_age_ms)) { *why = "controller link lost"; return Level::STOP; }
    if (!ahead) { *why = "no camera looks ahead: lost " + lost; return Level::STOP; }
    if (n > t_.camera_max_lost) { *why = "cameras lost: " + lost; return Level::STOP; }
    if (n) { *why = "camera lost: " + lost; return Level::DEFENSIVE; }
    if (watch_map_ && refused_ - refused_at_taken_ >= uint64_t(t_.map_refused_defensive)) { *why = "map refuses frames"; return Level::DEFENSIVE; }
    return Level::NORMAL;
}

Level DriveLevel::evaluate(uint64_t now) {
    std::string why;
    const Level l = judge(now, &why);
    if (l != Level::NORMAL) { well_ = false; level_ = l; reason_ = why; return level_; }
    if (!well_) { well_ = true; well_since_ = now; }
    // from DEFENSIVE after a while of health; at the very beginning, or after a STOP that is over, there is nothing to
    // recover from: whoever starts then is a person
    if (level_ != Level::DEFENSIVE || now - well_since_ >= t_.normal_again_after_ms) { level_ = Level::NORMAL; reason_.clear(); }
    return level_;
}

}  // namespace fault
