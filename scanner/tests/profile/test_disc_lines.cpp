#include <algorithm>
#include <cmath>
#include <gtest/gtest.h>
#include "geometry/rays.hpp"
#include "profile/disc_lines.hpp"
using namespace scanner;
TEST(DiscLines, MarksTheDiscAndWhatIsBeyondTheCropInBothCameras) {
  StereoModel m;
  m.cam0.K = m.cam1.K = cv::Matx33d(1000, 0, 700, 0, 1000, 500, 0, 0, 1);
  m.T = {-50, 7, 0};   // the cameras see a point on different lines
  const Rigid rig_from_tt{cv::Matx33d::eye(), {0, 0, 300}};
  const TurntableConfig t;   // disc top z = 0, dropped below 0.8 mm
  auto lines = [&](cv::Vec3d X) {
    const cv::Vec3d r = rig_from_tt * X;
    const cv::Point2d a = project_cam0(m, r), b = project_cam1(m, r);
    ProfilePoint p{cv::Vec3f(float(r[0]), float(r[1]), float(r[2])), 1, 2, 0, float(a.x), float(a.y)};
    const DiscLines d = disc_lines({p}, m, rig_from_tt.inverse(), t, LineAxis::Rows, 1088, 1088);
    long n0 = std::count(d.cam0.begin(), d.cam0.end(), 1), n1 = std::count(d.cam1.begin(), d.cam1.end(), 1);
    EXPECT_EQ(n0, n1);
    if (n0) { EXPECT_TRUE(d.cam0.at(size_t(std::lround(a.y)))); EXPECT_TRUE(d.cam1.at(size_t(std::lround(b.y)))); EXPECT_NE(std::lround(a.y), std::lround(b.y)); }
    return n0;
  };
  EXPECT_EQ(lines({10, 20, 0.1}), 1);    // the disc
  EXPECT_EQ(lines({10, 20, 5}), 0);      // the object
  EXPECT_EQ(lines({10, 20, -6}), 0);     // below the disc: a wrong pair
  EXPECT_EQ(lines({86, 0, -3}), 1);      // the bevel
  EXPECT_EQ(lines({0, 101, 20}), 1);     // beyond the crop
}
