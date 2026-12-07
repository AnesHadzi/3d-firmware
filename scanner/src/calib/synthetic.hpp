#pragma once
#include <cstdint>
#include <opencv2/core.hpp>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
namespace scanner {
// Render the ChArUco board as seen by cam (with distortion), board pose rvec/tvec (mm) in the camera frame.
// 8-bit, white board on black background, optional Gaussian noise sigma (grey levels). For tests.
cv::Mat render_charuco(const BoardConfig& board, const CameraModel& cam, const cv::Vec3d& rvec, const cv::Vec3d& tvec,
                       double noise_sigma = 0.0, uint64_t seed = 1);
}
