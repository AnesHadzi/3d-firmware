#pragma once
#include <functional>
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "laser/peaks.hpp"
namespace scanner {
// Where the laser can be in each line of camera `cam`: the pixels whose ray meets the calibrated laser plane at a depth
// (rig frame z) between z_min and z_max, widened by margin_px. Lines the plane never reaches in that depth get an empty
// range. Only for a fixed laser plane (a moving laser would need the range to follow it).
LaserRoi make_laser_roi(const StereoModel& m, const Plane& plane, int cam, LineAxis axis, double z_min_mm, double z_max_mm,
                        double margin_px);
// The same for any working volume: `inside` says whether a point of the rig frame (where the plane meets a pixel's ray)
// is in it, e.g. the cylinder over the turntable.
LaserRoi make_laser_roi(const StereoModel& m, const Plane& plane, int cam, LineAxis axis,
                        const std::function<bool(const cv::Vec3d&)>& inside, double margin_px);
// The ROI for a laser that moves (swept by hand or a mechanism): no plane, so the whole picture of a working volume.
// `outline` are points of its rig-frame surface (e.g. the rims of the cylinder over the turntable); the ROI of each line
// is where the convex hull of their pixels crosses it, widened by margin_px.
LaserRoi make_volume_roi(const StereoModel& m, int cam, LineAxis axis, const std::vector<cv::Vec3d>& outline, double margin_px);
// Share of the image (0..1) that the ROI leaves in: for the log.
double roi_area_share(const LaserRoi& roi, int line_length);
}  // namespace scanner
