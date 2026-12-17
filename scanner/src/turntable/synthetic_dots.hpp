#pragma once
#include <cstdint>
#include "common/image.hpp"
#include "geometry/camera_model.hpp"
#include "turntable/dot_table.hpp"
namespace scanner {
struct DotRender {
  double black = 60, dot_level = 100;   // counts: the sensor black level and how far a white dot rises above the dark disc
  double blur_px = 1.0, noise = 2.0;    // Gaussian blur sigma and noise sigma
  uint64_t seed = 1;
};
// For tests and tools: the dots of `table` as camera `cam` sees them when the turntable has pose `cam_from_tt`
// (each dot is its rim circle projected with the lens distortion, antialiased, blurred, with noise). Dots that face away are left out.
Image16 render_dots(const CameraModel& cam, const Rigid& cam_from_tt, const DotTable& table, const DotRender& r = {});
}  // namespace scanner
