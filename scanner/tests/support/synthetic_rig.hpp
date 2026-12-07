#pragma once
// Shared synthetic stereo rig for geometry / profile / calibration tests.
//
// Two cameras 60 deg apart, each 30 deg from the laser plane, 239 mm to the origin; 4 mm lens on 3.45 um pixels
// (fx = fy = 1159.4, cx = 727.5, cy = 543.5), small distortion k1 = -0.05. Rig frame = cam0. Plane passes through
// the aim point.
//
// Construction (world frame W, mm; y points down like image rows):
//   aim point A = (0, 0, 0); laser plane x = 0 (contains A and the vertical axis through it).
//   camera centers C0 = (-239 sin30, 0, -239 cos30) = (-119.5, 0, -206.98), C1 = (+119.5, 0, -206.98), both
//   looking at A, image y axis = world y. Each optical axis makes 30 deg with the laser plane (60 deg between them).
//   World -> camera i: X_ci = R_i (X_w - C_i). Rig = cam0: R = R1 R0^T, T = R1 (C0 - C1) (|T| = 239 mm).
//   In the rig frame: aim point = (0, 0, 239); plane n = R0 (1, 0, 0) = (cos30, 0, sin30) = (0.866, 0, 0.5),
//   d = 119.5 mm. Cam1 is the mirror image of cam0 in the laser plane, so a plane point projects to the same
//   (sub-pixel) row in both cameras. The laser line is near-vertical in the images: use LineAxis::Rows.
#include <cstdint>
#include <vector>
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "laser/peaks.hpp"
namespace scanner::test {
struct SyntheticRig { StereoModel model; Plane plane; cv::Vec3d aim_point; };
SyntheticRig make_rig(bool distortion = true);
// Points on the laser plane (a vertical line of a cylinder of radius r around the aim point's vertical axis), mm.
// Concretely: world points (0, y, -r(y)) with r(y) = 25 + 10 (y / half_height)^2 (a slightly bulging "vase"
// front line, so the points are not collinear and also suit plane fits). Each point is placed on an exact
// integer cam0 image row (so it is also exactly on a row in cam1); the n rows are spread evenly over
// y in [-half_height, half_height]. Duplicate rows are dropped, so fewer than n points can come back when n
// exceeds the number of rows covered (about 4.9 rows per mm of height). Returned in the rig frame.
std::vector<cv::Vec3d> plane_points(const SyntheticRig& rig, int n, double half_height_mm = 80);
// Peaks for one camera from rig points: one peak per line nearest to each projected point, fwhm = 3.
// pos = projected coordinate along the search direction (+ N(0, noise_px) noise), reason Ok, value 400,
// width 3, col = round(pos); every other line NoLaser. When several points fall on one line, the one whose
// projection is closest to the line center wins. Lines span the full sensor (1088 rows or 1456 columns).
Peaks peaks_from_points(const SyntheticRig& rig, int cam, const std::vector<cv::Vec3d>& X, LineAxis axis,
                        double noise_px = 0, uint64_t seed = 1);
}  // namespace scanner::test
