#pragma once
#include <string>
#include <utility>
#include <vector>
#include "calib/board.hpp"
#include "geometry/camera_model.hpp"
namespace scanner {
struct ViewReport { std::string name; int corners0 = 0, corners1 = 0, markers0 = 0, markers1 = 0;
                    double err0 = -1, err1 = -1, err_stereo = -1; bool used0 = false, used1 = false, used_pair = false; std::string note; };
struct CalibResult {
  StereoModel model; double rms0 = 0, rms1 = 0, rms_stereo = 0; double baseline_mm = 0, axis_angle_deg = 0;
  double coverage0 = 0, coverage1 = 0; std::vector<cv::Point2f> pts0, pts1;   // corners of the views used per camera (for the report)
  std::vector<std::pair<Detection, Detection>> used;   // the board corners of the picture pairs used for the two cameras together
  std::vector<ViewReport> views; std::vector<std::string> warnings;
};
struct CalibInput { std::string name; cv::Mat img0, img1; };   // 8-bit grayscale
// Spec 5.9. Throws CalibError (message lists counts) if fewer than limits.min_images_per_cam / min_pairs usable;
// the partial result is still available via the out-parameter for the report.
CalibResult calibrate_stereo(const std::vector<CalibInput>& views, const BoardConfig& board,
                             const CalibLimits& limits, CalibResult* partial_on_error = nullptr);
std::string format_report(const CalibResult& r);
}
