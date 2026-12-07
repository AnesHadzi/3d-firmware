#pragma once
#include <opencv2/core.hpp>
#include <vector>
namespace scanner {
struct CameraModel { cv::Matx33d K = cv::Matx33d::eye(); std::vector<double> dist = std::vector<double>(5, 0.0); cv::Size size{1456, 1088}; };
// X_cam1 = R * X_cam0 + T. Rig frame = cam0.
struct StereoModel { CameraModel cam0, cam1; cv::Matx33d R = cv::Matx33d::eye(); cv::Vec3d T{0, 0, 0}; };
}
