#pragma once
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "common/config.hpp"
#include "common/image.hpp"
namespace scanner {
struct Detection {
  std::vector<int> ids; std::vector<cv::Point2f> corners;   // ChArUco corners
  int markers = 0;                                          // ArUco markers found
};
// img: 8-bit grayscale. Uses cv::aruco::CharucoDetector; legacy pattern from cfg.
Detection detect_charuco(const cv::Mat& img8, const BoardConfig& cfg);
// Object points (mm, z = 0) for the given ChArUco ids, x scaled by square_x_mm, y by square_y_mm.
std::vector<cv::Point3f> object_points(const BoardConfig& cfg, const std::vector<int>& ids);
// 10-bit Image16 -> 8-bit cv::Mat (value >> 2).
cv::Mat to_gray8(const Image16& img);
}
