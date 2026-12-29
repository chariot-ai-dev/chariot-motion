// safety_limits.hh: the box around the chair that must stay free, read from the file the chariot master generates
// (config/geometry/limits/safety_limits.json; the source is chariot-device). There are no numbers here and no
// defaults: without a sound file the chair does not drive itself.
#pragma once
#include <string>

namespace wc {

// Metres from base_link, the midpoint of the drive axle.
struct SafetyLimits {
    double front = 0, rear = 0, side = 0;                  // the driving box: swept along the motion, kept free
    double body_front = 0, body_rear = 0, body_side = 0;   // the chair's own outline inside it (box minus margin)
    bool valid() const;                                    // all finite, the outline > 0 and inside the box
};

// false + why: no such file, not that file, a value missing or absurd. `out` is then not valid().
bool load_safety_limits(const std::string& path, SafetyLimits* out, std::string* why);

}  // namespace wc
