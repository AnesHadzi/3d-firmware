#include <gtest/gtest.h>
#include <cmath>
#include "turntable/circle.hpp"
using namespace scanner;

TEST(Circle, FitsATiltedRingSeenOverAThirdOfItsLength) {
  const cv::Vec3d c(10, -20, 400), e1(1, 0, 0), e2(0, std::cos(0.5), std::sin(0.5)), n = e1.cross(e2);
  std::vector<cv::Vec3d> P;
  for (int i = 0; i <= 24; ++i) { const double a = i * 5 * CV_PI / 180; P.push_back(c + 87.5 * (std::cos(a) * e1 + std::sin(a) * e2)); }
  Circle3 C;
  ASSERT_TRUE(fit_circle(P, C));
  EXPECT_LT(cv::norm(C.c - c), 1e-6);
  EXPECT_NEAR(C.r, 87.5, 1e-6);
  EXPECT_NEAR(std::abs(C.n.dot(n)), 1, 1e-9);   // either side up
}

TEST(Circle, RefusesThreePoints) {
  Circle3 C;
  EXPECT_FALSE(fit_circle({{1, 0, 0}, {0, 1, 0}, {-1, 0, 0}}, C));
}
