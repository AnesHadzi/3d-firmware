#pragma once
#include <opencv2/objdetect/aruco_board.hpp>
#include "common/config.hpp"
namespace scanner {
// OpenCV board built with square_x_mm for both directions (y stretch is applied to object points separately).
// Throws CalibError for an unknown dictionary or an invalid board definition.
cv::aruco::CharucoBoard make_cv_board(const BoardConfig& cfg);
}
