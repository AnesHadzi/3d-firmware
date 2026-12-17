#pragma once
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "laser/peaks.hpp"
namespace scanner {
// Where the laser can be in each line of camera `cam`: the pixels whose ray meets the calibrated laser plane at a depth
// (rig frame z) between z_min and z_max, widened by margin_px. Lines the plane never reaches in that depth get an empty
// range. Only for a fixed laser plane (a moving laser would need the range to follow it).
LaserRoi make_laser_roi(const StereoModel& m, const Plane& plane, int cam, LineAxis axis, double z_min_mm, double z_max_mm,
                        double margin_px);
}  // namespace scanner
