#include "calib/board.hpp"
#include <algorithm>
#include <utility>
#include <opencv2/imgproc.hpp>
#include <opencv2/objdetect/charuco_detector.hpp>
#include "calib/board_internal.hpp"
#include "common/errors.hpp"
namespace scanner {
namespace {
const std::pair<const char*, int> kDicts[] = {
    {"DICT_4X4_50", cv::aruco::DICT_4X4_50},       {"DICT_4X4_100", cv::aruco::DICT_4X4_100},
    {"DICT_4X4_250", cv::aruco::DICT_4X4_250},     {"DICT_4X4_1000", cv::aruco::DICT_4X4_1000},
    {"DICT_5X5_50", cv::aruco::DICT_5X5_50},       {"DICT_5X5_100", cv::aruco::DICT_5X5_100},
    {"DICT_5X5_250", cv::aruco::DICT_5X5_250},     {"DICT_5X5_1000", cv::aruco::DICT_5X5_1000},
    {"DICT_6X6_50", cv::aruco::DICT_6X6_50},       {"DICT_6X6_100", cv::aruco::DICT_6X6_100},
    {"DICT_6X6_250", cv::aruco::DICT_6X6_250},     {"DICT_6X6_1000", cv::aruco::DICT_6X6_1000},
    {"DICT_7X7_50", cv::aruco::DICT_7X7_50},       {"DICT_7X7_100", cv::aruco::DICT_7X7_100},
    {"DICT_7X7_250", cv::aruco::DICT_7X7_250},     {"DICT_7X7_1000", cv::aruco::DICT_7X7_1000},
    {"DICT_ARUCO_ORIGINAL", cv::aruco::DICT_ARUCO_ORIGINAL},
    {"DICT_APRILTAG_16h5", cv::aruco::DICT_APRILTAG_16h5}, {"DICT_APRILTAG_25h9", cv::aruco::DICT_APRILTAG_25h9},
    {"DICT_APRILTAG_36h10", cv::aruco::DICT_APRILTAG_36h10}, {"DICT_APRILTAG_36h11", cv::aruco::DICT_APRILTAG_36h11},
};
// OpenCV 4.10's CharucoDetector::detectBoard interpolates ChArUco corners about +0.5 px off in x and y, even with
// CORNER_REFINE_SUBPIX (confirmed independently in review; measured 0.5 px on synthetic renders,
// tests/calib/test_synthetic.cpp). A plain cornerSubPix on the detected corners removes it. The window stays inside
// the white gap between a corner and the nearest marker: (1 - marker_ratio) / 2 of the smallest corner spacing.
void refine_corners(const cv::Mat& gray, std::vector<cv::Point2f>& corners, double marker_ratio) {
  if (corners.empty()) return;
  double spacing = 1e9;
  for (size_t i = 0; i < corners.size(); ++i)
    for (size_t j = i + 1; j < corners.size(); ++j) spacing = std::min(spacing, double(cv::norm(corners[i] - corners[j])));
  int half = 3;
  if (corners.size() > 1) half = std::clamp(int(0.8 * 0.5 * (1.0 - marker_ratio) * spacing), 2, 7);
  cv::cornerSubPix(gray, corners, cv::Size(half, half), cv::Size(-1, -1),
                   cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-4));
}
}  // namespace

cv::aruco::CharucoBoard make_cv_board(const BoardConfig& cfg) {
  int dict = -1;
  for (const auto& [name, id] : kDicts)
    if (cfg.dictionary == name) dict = id;
  if (dict < 0) throw CalibError("unknown ArUco dictionary: " + cfg.dictionary);
  if (cfg.cols < 2 || cfg.rows < 2 || cfg.square_x_mm <= 0 || cfg.square_y_mm <= 0 || cfg.marker_ratio <= 0 ||
      cfg.marker_ratio >= 1)
    throw CalibError("invalid board definition");
  cv::aruco::CharucoBoard board(cv::Size(cfg.cols, cfg.rows), float(cfg.square_x_mm),
                                float(cfg.square_x_mm * cfg.marker_ratio), cv::aruco::getPredefinedDictionary(dict));
  board.setLegacyPattern(cfg.legacy_pattern);
  return board;
}

Detection detect_charuco(const cv::Mat& img8, const BoardConfig& cfg) {
  Detection det;
  if (img8.empty()) return det;
  cv::Mat gray = img8;
  if (gray.channels() != 1) cv::extractChannel(img8, gray, 0);
  if (gray.depth() != CV_8U) gray.convertTo(gray, CV_8U);
  cv::aruco::CharucoDetector detector(make_cv_board(cfg));
  std::vector<std::vector<cv::Point2f>> marker_corners;
  std::vector<int> marker_ids;
  detector.detectBoard(gray, det.corners, det.ids, marker_corners, marker_ids);
  det.markers = int(marker_ids.size());
  refine_corners(gray, det.corners, cfg.marker_ratio);
  return det;
}

std::vector<cv::Point3f> object_points(const BoardConfig& cfg, const std::vector<int>& ids) {
  const auto board = make_cv_board(cfg);
  const auto& all = board.getChessboardCorners();
  const float sy = float(cfg.square_y_mm / cfg.square_x_mm);
  std::vector<cv::Point3f> out;
  out.reserve(ids.size());
  for (int id : ids) {
    if (id < 0 || size_t(id) >= all.size()) throw CalibError("ChArUco corner id out of range: " + std::to_string(id));
    const auto& p = all[size_t(id)];
    out.emplace_back(p.x, p.y * sy, 0.f);
  }
  return out;
}

cv::Mat to_gray8(const Image16& img) {
  cv::Mat out(img.height, img.width, CV_8U);
  for (int y = 0; y < img.height; ++y) {
    auto* row = out.ptr<uint8_t>(y);
    for (int x = 0; x < img.width; ++x) row[x] = uint8_t(std::min<int>(img.at(x, y) >> 2, 255));
  }
  return out;
}
}  // namespace scanner
