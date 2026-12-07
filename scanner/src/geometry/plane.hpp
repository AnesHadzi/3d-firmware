#pragma once
#include <cstdint>
#include <optional>
#include <vector>
#include "geometry/rays.hpp"
namespace scanner {
// n.X = d, |n| = 1, rig frame, mm.
struct Plane { cv::Vec3d n{0, 0, 1}; double d = 0; double rms_mm = 0; int n_points = 0; };
double signed_distance(const Plane& p, const cv::Vec3d& X);
// nullopt if |n.d| < 1e-9 or the hit is behind the ray origin.
std::optional<cv::Vec3d> intersect(const Ray& r, const Plane& p);
// Least-squares plane through points (SVD of centered points). Requires >= 3 points.
Plane fit_plane_lsq(const std::vector<cv::Vec3d>& pts);
struct PlaneFit { Plane plane; std::vector<int> inliers; };
// RANSAC with 3-point samples, then LSQ on inliers. Deterministic for a given seed. nullopt if < 3 points or no model.
std::optional<PlaneFit> fit_plane_ransac(const std::vector<cv::Vec3d>& pts, double inlier_mm, int iters, uint64_t seed = 1);
}
