#pragma once
#include <vector>
#include "geometry/camera_model.hpp"
#include "laser/peaks.hpp"
namespace scanner {
// Where the laser is searched in the pictures of camera `cam`: it moves, so on the turntable as a whole. `rim` are points of
// the disc edge at table level (rig frame). Kept: between the left and right edge of the disc in the picture and from the
// top of the image down to its lowest edge, each widened by margin_px. Cut: left and right of the disc and below it.
// Nothing is cut above: a part standing on the disc reaches up in the picture. No depth is used.
LaserRoi make_disc_roi(const StereoModel& m, int cam, LineAxis axis, const std::vector<cv::Vec3d>& rim, double margin_px);
// Share of the image (0..1) that the ROI leaves in: for the log.
double roi_area_share(const LaserRoi& roi, int line_length);
}  // namespace scanner
