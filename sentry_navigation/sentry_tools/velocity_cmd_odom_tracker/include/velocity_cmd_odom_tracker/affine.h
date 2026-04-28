#ifndef VELOCITY_CMD_ODOM_TRACKER_AFFINE_H
#define VELOCITY_CMD_ODOM_TRACKER_AFFINE_H

#include <cmath>
#include <string>

namespace vel_cmd_odom {

struct Affine {
  double a{1.0};
  double b{0.0};

  double inv(double y) const {
    if (std::abs(a) < 1e-9) return 0.0;
    return (y - b) / a;
  }

  double fwd(double x) const { return a * x + b; }
};

inline void normalizeMappingString(std::string& s) {
  for (auto& c : s) {
    c = static_cast<char>(::tolower(c));
  }
}

}  // namespace vel_cmd_odom

#endif
