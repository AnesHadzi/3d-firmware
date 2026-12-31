#pragma once
#include <cmath>
#include "common/config.hpp"
namespace scanner {
// Whether a point (mm, the turntable's frame: z = 0 at the disc top) belongs into a scan: inside the cylinder over the disc, and not the disc itself.
inline bool in_scan(double x, double y, double z, const TurntableConfig& t) {
  if (t.drop_disc_mm > 0 && !(z >= t.drop_disc_mm)) return false;
  return std::hypot(x, y) <= t.crop_radius_mm && z >= t.crop_z_min_mm && z <= t.crop_z_max_mm;
}
}  // namespace scanner
