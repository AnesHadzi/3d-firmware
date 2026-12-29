#pragma once
#include <opencv2/core.hpp>
namespace scanner::test {
// n . X = d, |n| = 1, rig frame, mm: the sheet of light the synthetic points lie in.
struct Plane { cv::Vec3d n{0, 0, 1}; double d = 0; };
inline double signed_distance(const Plane& p, const cv::Vec3d& X) { return p.n.dot(X) - p.d; }
}  // namespace scanner::test
