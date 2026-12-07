#include <gtest/gtest.h>
#include "calib/board.hpp"
#include "calib/calibrate.hpp"
#include "calib/synthetic.hpp"
#include "calib_test_rig.hpp"
#include "common/errors.hpp"
using namespace scanner;

TEST(Board, ObjectPointsScaleYOnly) {
  BoardConfig b;
  b.square_x_mm = 22.0; b.square_y_mm = 22.1;
  // id 0 = first inner corner (1 square, 1 square); id 10 = first corner of the second inner row (11 x 8 board).
  const auto pts = object_points(b, {0, 1, 10, 69});
  ASSERT_EQ(pts.size(), 4u);
  EXPECT_NEAR(pts[0].x, 22.0, 1e-4); EXPECT_NEAR(pts[0].y, 22.1, 1e-4); EXPECT_EQ(pts[0].z, 0.f);
  EXPECT_NEAR(pts[1].x, 44.0, 1e-4); EXPECT_NEAR(pts[1].y, 22.1, 1e-4);
  EXPECT_NEAR(pts[2].x, 22.0, 1e-4); EXPECT_NEAR(pts[2].y, 44.2, 1e-4);
  EXPECT_NEAR(pts[3].x, 220.0, 1e-3); EXPECT_NEAR(pts[3].y, 154.7, 1e-3);
}

TEST(Board, ObjectPointsBadIdThrows) {
  BoardConfig b;
  EXPECT_THROW(object_points(b, {70}), CalibError);
  EXPECT_THROW(object_points(b, {-1}), CalibError);
}

TEST(Board, UnknownDictionaryThrows) {
  BoardConfig b;
  b.dictionary = "DICT_4X4_9999";
  EXPECT_THROW(detect_charuco(cv::Mat::zeros(100, 100, CV_8U), b), CalibError);
}

TEST(Board, BlankImageNoMarkersNoCorners) {
  BoardConfig b;
  const Detection d = detect_charuco(cv::Mat(1088, 1456, CV_8U, cv::Scalar(128)), b);
  EXPECT_EQ(d.markers, 0);
  EXPECT_EQ(d.corners.size(), 0u);
  EXPECT_EQ(d.ids.size(), 0u);
}

TEST(Board, ToGray8ShiftsAndClamps) {
  Image16 img(3, 1);
  img.at(0, 0) = 0; img.at(1, 0) = 1023; img.at(2, 0) = 4000;
  const cv::Mat g = to_gray8(img);
  ASSERT_EQ(g.type(), CV_8U);
  EXPECT_EQ(g.at<uint8_t>(0, 0), 0);
  EXPECT_EQ(g.at<uint8_t>(0, 1), 255);
  EXPECT_EQ(g.at<uint8_t>(0, 2), 255);
}

static cv::Mat legacy_render(const cv::Vec3d& tvec_shift, uint64_t seed) {
  BoardConfig legacy;
  legacy.legacy_pattern = true;
  const CameraModel cam = calibtest::make_cam(true);
  const cv::Vec3d tvec(-0.5 * legacy.cols * legacy.square_x_mm, -0.5 * legacy.rows * legacy.square_y_mm, 300);
  return render_charuco(legacy, cam, cv::Vec3d(0.05, 0.1, 0), tvec + tvec_shift, 1.0, seed);
}

TEST(Board, LegacyMismatchMarkersButNoCorners) {
  const cv::Mat img = legacy_render({0, 0, 0}, 1);
  BoardConfig legacy;
  legacy.legacy_pattern = true;
  EXPECT_GE(detect_charuco(img, legacy).corners.size(), 60u);   // matching setting works
  BoardConfig modern;                                            // legacy_pattern = false
  const Detection d = detect_charuco(img, modern);
  EXPECT_GT(d.markers, 0);
  EXPECT_EQ(d.corners.size(), 0u);
}

TEST(Board, LegacyMismatchCalibrateWarns) {
  std::vector<CalibInput> views;
  for (int i = 0; i < 3; ++i) {
    const cv::Vec3d shift(5.0 * i, -4.0 * i, 10.0 * i);
    views.push_back({"view" + std::to_string(i), legacy_render(shift, 10 + i), legacy_render(shift, 20 + i)});
  }
  views.push_back({"blank", cv::Mat(1088, 1456, CV_8U, cv::Scalar(0)), cv::Mat(1088, 1456, CV_8U, cv::Scalar(0))});
  CalibResult partial;
  BoardConfig modern;
  EXPECT_THROW(calibrate_stereo(views, modern, CalibLimits{}, &partial), CalibError);
  ASSERT_EQ(partial.views.size(), 4u);
  bool legacy_warning = false;
  for (const auto& w : partial.warnings)
    if (w.find("legacy") != std::string::npos) {
      legacy_warning = true;
      EXPECT_NE(w.find("6 images"), std::string::npos) << w;
    }
  EXPECT_TRUE(legacy_warning);
  EXPECT_NE(partial.views[0].note.find("legacy"), std::string::npos) << partial.views[0].note;
  EXPECT_EQ(partial.views[3].markers0, 0);
  EXPECT_FALSE(partial.views[3].note.empty());
  EXPECT_FALSE(partial.views[3].used0);
  EXPECT_NO_THROW(format_report(partial));
}
