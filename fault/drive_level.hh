// drive_level.hh: what health means for driving. One table (drive_level.json) turns the health of the inputs into one
// level: NORMAL, DEFENSIVE (slower, more distance, not where only a lost camera would look) or STOP. Every age limit of
// the chair's motion nodes is in that file. No Theia, no I/O but reading the two files, time injected.
//
//   one camera lost, or the map refuses frames               DEFENSIVE
//   more than max_lost cameras lost; none that works looks ahead; the map without a new frame, no odometry, no
//   arbiter, or no link to the vehicle controller for longer than its limit                                   STOP
//
// DEFENSIVE goes back to NORMAL by itself, after everything was well for normal_again_after_ms. Nothing here leads out
// of a STOP: the planner ends the drive on it, and only a person's new start begins another (wc/planner.hh).
//
// The trajectory and the command are watched where they are used, the trajectory by WcControl and the command by the
// arbiter's gate, because a planner cannot see its own silence. Both end the drive. Their limits are in the same table.
//
// Below all this the vehicle controller has its own rules (age of a command, parking brake). They are not touched.
#pragma once
#include <cstdint>
#include <string>
#include <vector>

namespace fault {

struct Table {
    uint64_t camera_max_age_ms = 0; int camera_max_lost = -1; double camera_half_view = 0;   // rad
    uint64_t map_max_age_ms = 0; int map_refused_defensive = 0;    // refused in a row, since the last frame taken
    uint64_t odometry_max_age_ms = 0, arbiter_max_age_ms = 0, link_max_age_ms = 0;
    uint64_t trajectory_slow_after_ms = 0, trajectory_max_age_ms = 0, command_max_age_ms = 0;
    double   defensive_speed = 0, defensive_gap = 0;               // m/s, m
    uint64_t normal_again_after_ms = 0;
    bool valid() const;
};
// No defaults: a missing or absurd value makes the whole table invalid, and without a table nothing drives.
bool load_table(const std::string& path, Table* out, std::string* why);

// A camera of the rig, from the generated config/geometry/cameras/rig_poses.json. Metres and rad in base_link.
struct Camera { std::string name; double x = 0, y = 0, yaw = 0; };
bool load_rig(const std::string& path, std::vector<Camera>* out, std::string* why);

enum class Level : uint8_t { NORMAL = 0, DEFENSIVE = 1, STOP = 2 };
const char* to_string(Level l);

class DriveLevel {
public:
    // An empty rig: the cameras are NOT watched. Only for a simulation whose map does not come from cameras.
    DriveLevel(Table t, std::vector<Camera> rig, bool watch_map = true);

    // The time of a measurement is monotonic, ms. One that lies ahead of now does not count.
    void on_camera(const std::string& name, bool ok, uint64_t frame_ms);
    void on_map(uint64_t frame_ms);                      // the map took a frame, captured then
    void on_map_refused(uint64_t total);                 // its count of refused frames
    void on_odometry(uint64_t ms);
    void on_arbiter(uint64_t ms);
    void on_link(bool up, uint64_t ms);

    Level evaluate(uint64_t now);
    const std::string& reason() const { return reason_; }

    // Would only a lost camera see the point (base_link, m)? As of the last evaluate().
    bool only_lost_camera_sees(double x, double y) const;
    const Table& table() const { return t_; }

private:
    struct Seen { bool have = false; uint64_t ms = 0; };
    struct Cam { Camera c; Seen frame; bool ok = false, works = false; };
    static void take(Seen& s, uint64_t ms) { if (!s.have || ms >= s.ms) s = {true, ms}; }
    static bool fresh(const Seen& s, uint64_t now, uint64_t limit);
    bool sees(const Camera& c, double x, double y) const;
    Level judge(uint64_t now, std::string* why);

    Table t_;
    std::vector<Cam> cams_;
    bool watch_map_;
    Seen map_, odometry_, arbiter_, link_;
    bool link_up_ = false;
    uint64_t refused_ = 0, refused_at_taken_ = 0;
    Level level_ = Level::STOP;
    std::string reason_ = "not evaluated";
    bool well_ = false; uint64_t well_since_ = 0;
};

// Two clocks of one host never agree to the millisecond; a stamp further ahead than this is wrong.
constexpr uint64_t kAheadMs = 50;

// The monotonic time (ms) of a measurement stamped with the wall clock (ns). false: the stamp is ahead of the clock.
inline bool measured_ms(uint64_t wall_stamp_ns, uint64_t now_wall_ns, uint64_t now_ms, uint64_t* out) {
    if (wall_stamp_ns > now_wall_ns) { *out = now_ms; return wall_stamp_ns - now_wall_ns <= kAheadMs * 1000000ull; }
    const uint64_t age = (now_wall_ns - wall_stamp_ns) / 1000000ull;
    *out = age < now_ms ? now_ms - age : 0;
    return true;
}

}  // namespace fault
