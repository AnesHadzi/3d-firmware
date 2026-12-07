#pragma once
#include <optional>
#include <vector>
#include "geometry/camera_model.hpp"
namespace scanner {
struct Ray { cv::Vec3d o; cv::Vec3d d; };  // d unit length
// Unit ray directions in the camera's own frame for distorted pixel coordinates (cv::undistortPoints).
std::vector<cv::Vec3d> pixel_dirs(const CameraModel& cam, const std::vector<cv::Point2d>& px);
// cam0 ray in the rig frame (origin 0).
Ray cam0_ray(const cv::Vec3d& dir_cam0);
// cam1 ray in the rig frame: o = -R^T T, d = R^T dir.
Ray cam1_ray(const StereoModel& m, const cv::Vec3d& dir_cam1);
// Project a rig-frame point into cam0 or cam1 pixels (with distortion).
cv::Point2d project_cam0(const StereoModel& m, const cv::Vec3d& X);
cv::Point2d project_cam1(const StereoModel& m, const cv::Vec3d& X);
struct Triangulated { cv::Vec3d X; double gap_mm; };
// Midpoint method. nullopt if the rays are near parallel (1 - (a.d.b.d)^2 < 1e-12) or the point is behind either camera.
std::optional<Triangulated> triangulate_midpoint(const Ray& a, const Ray& b);
}
