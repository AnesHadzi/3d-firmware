#pragma once
#include <vector>
#include <opencv2/core.hpp>
namespace scanner {
struct Circle3 { cv::Vec3d c, n; double r = 0; };   // center, unit normal of its plane (either side), radius
// Least-squares circle through the points (plane by SVD, circle by the algebraic fit in the plane). Needs 4 points.
bool fit_circle(const std::vector<cv::Vec3d>& P, Circle3& out);
}  // namespace scanner
