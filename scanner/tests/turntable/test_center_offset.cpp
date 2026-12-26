#include <gtest/gtest.h>
#include <cmath>
#include "turntable/center_offset.hpp"
using namespace scanner;
namespace {
constexpr double kRad = CV_PI / 180;
// A disc whose center is at `o` (disc frame) from the motor axis, turned by th.
Rigid disc(double th, cv::Vec3d o) {
  const Rigid spin{rot_exp({0, 0, th * kRad}), {0, 0, 0}};
  return spin * Rigid{cv::Matx33d::eye(), o};
}
}  // namespace

TEST(CenterOffset, IsTheDiscCenterFromTheAxisInTheDiscsOwnFrame) {
  std::vector<Rigid> poses;
  for (int th = 0; th < 360; th += 5) poses.push_back(disc(th, {1.5, -2.1, 0}));
  const cv::Vec2d o = center_offset(poses, Rigid{});
  EXPECT_NEAR(o[0], 1.5, 1e-9);
  EXPECT_NEAR(o[1], -2.1, 1e-9);
}

TEST(CenterOffset, HomeTurnsTheOffsetTowardTheCamera) {
  const cv::Vec2d o(0, 2);                              // 90 deg in the disc frame
  Rigid axis_from_rig; axis_from_rig.t = {300, 0, 200};   // the camera is at azimuth 0: home is turn -90
  // The motor's MOVE +d changes the turn angle by -d.
  EXPECT_NEAR(*home_move_deg(o, axis_from_rig, -90), 0, 1e-9);
  EXPECT_NEAR(*home_move_deg(o, axis_from_rig, 0), 90, 1e-9);
  EXPECT_NEAR(*home_move_deg(o, axis_from_rig, 170), -100, 1e-9);   // the short way round
}

TEST(CenterOffset, ACenteredDiscHasNoHome) {
  EXPECT_FALSE(home_move_deg({0.3, 0.2}, Rigid{}, 40).has_value());
}

TEST(CenterOffset, ADiscFarFromItsCalibratedDistanceMeansTheTurntableMoved) {
  const cv::Vec2d o(-2.47, -0.65);   // 2.56 mm, as on the prototype
  EXPECT_FALSE(disc_off_its_axis(o, {-1.2, -1.6, -0.1}));    // a good scan
  EXPECT_FALSE(disc_off_its_axis(o, {3.6, -0.4, -0.1}));     // the axis about 1 mm off: still tells the quarter turns apart
  EXPECT_TRUE(disc_off_its_axis(o, {-14.4, -1.4, 0.4}));     // seen on the prototype: numbered a quarter turn wrong
  EXPECT_TRUE(disc_off_its_axis({0, 0}, {5, 0, 0}));         // a centered disc far from the axis
}
