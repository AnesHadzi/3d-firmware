#pragma once
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "laser/peaks.hpp"
namespace scanner {
struct PlaneFitReport { Plane plane; double inlier_share = 0; int n_points = 0; std::vector<double> bin_mean_mm; bool smile_warning = false; std::string text; };
// Two-camera points from epipolar-matched peaks of many stops (no plane yet), then RANSAC + LSQ (spec 5.9).
// Throws CalibError if fewer than 100 points.
PlaneFitReport fit_laser_plane(const StereoModel& m, const std::vector<std::pair<Peaks, Peaks>>& stops, const ProfileConfig& cfg);
}
