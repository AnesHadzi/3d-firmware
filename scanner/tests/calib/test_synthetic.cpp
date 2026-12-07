#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>
#include "calib/board.hpp"
#include "calib/synthetic.hpp"
#include "calib_test_rig.hpp"
using namespace scanner;

TEST(Synthetic, FrontalBoardAllCornersMatchProjection) {
  BoardConfig b;
  const CameraModel cam = calibtest::make_cam(true);
  // Board parallel to the sensor, centered on the optical axis, 300 mm away.
  const cv::Vec3d rvec(0, 0, 0), tvec(-0.5 * b.cols * b.square_x_mm, -0.5 * b.rows * b.square_y_mm, 300);
  const cv::Mat img = render_charuco(b, cam, rvec, tvec, 1.0, 7);
  ASSERT_EQ(img.type(), CV_8U);
  ASSERT_EQ(img.size(), cam.size);
  const Detection d = detect_charuco(img, b);
  ASSERT_EQ(d.corners.size(), 70u);
  ASSERT_EQ(d.ids.size(), 70u);
  std::vector<cv::Point2f> proj;
  cv::projectPoints(object_points(b, d.ids), rvec, tvec, cv::Mat(cam.K), cv::Mat(cam.dist), proj);
  double worst = 0;
  for (size_t i = 0; i < proj.size(); ++i) worst = std::max(worst, double(cv::norm(proj[i] - d.corners[i])));
  RecordProperty("worst_px", std::to_string(worst));
  std::printf("frontal: worst corner error %.4f px\n", worst);
  EXPECT_LT(worst, 0.3);
}

TEST(Synthetic, BackgroundAndLevels) {
  BoardConfig b;
  const CameraModel cam = calibtest::make_cam(false);
  const cv::Vec3d rvec(0, 0, 0), tvec(-0.5 * b.cols * b.square_x_mm, -0.5 * b.rows * b.square_y_mm, 600);
  const cv::Mat img = render_charuco(b, cam, rvec, tvec);
  EXPECT_EQ(img.at<uint8_t>(0, 0), 0);                 // background outside the board
  double mn, mx;
  cv::minMaxLoc(img(cv::Rect(600, 450, 256, 188)), &mn, &mx);
  EXPECT_GE(mn, 19);
  EXPECT_LE(mx, 231);
}

TEST(Synthetic, StretchedBoardMatchesStretchedObjectPoints) {
  BoardConfig b;
  b.square_y_mm = 23.0;   // exaggerated stretch so a wrong scale would be visible
  const CameraModel cam = calibtest::make_cam(true);
  const cv::Vec3d rvec(0.1, -0.15, 0.05), tvec(-0.5 * b.cols * b.square_x_mm, -0.5 * b.rows * b.square_y_mm, 320);
  const cv::Mat img = render_charuco(b, cam, rvec, tvec, 1.0, 3);
  const Detection d = detect_charuco(img, b);
  ASSERT_GE(d.corners.size(), 60u);
  std::vector<cv::Point2f> proj;
  cv::projectPoints(object_points(b, d.ids), rvec, tvec, cv::Mat(cam.K), cv::Mat(cam.dist), proj);
  for (size_t i = 0; i < proj.size(); ++i) EXPECT_LT(cv::norm(proj[i] - d.corners[i]), 0.3) << "id " << d.ids[i];
}
