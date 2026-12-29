#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <random>
#include "profile/laser_axis.hpp"
using namespace scanner;
namespace {
const cv::Vec3d kDir = cv::normalize(cv::Vec3d(0.97, -0.25, 0.02));
// One picture: the sheet at angle t (rad) over a surface with a step, 0.02 mm noise. sheet_shift moves the axis (a bump).
std::vector<ProfilePoint> picture(double t, unsigned seed, int n = 300, cv::Vec3d shift = {0, 0, 0}) {
  std::mt19937 g(seed);
  std::normal_distribution<double> e(0, 0.02);
  const cv::Vec3d e1 = cv::normalize(cv::Vec3d(0, 0, 1).cross(kDir)), N = std::cos(t) * e1 + std::sin(t) * kDir.cross(e1), along = N.cross(kDir);
  std::vector<ProfilePoint> o;
  for (int i = 0; i < n; ++i) {
    const double u = -30 + 60.0 * i / n, depth = 380 + 0.3 * u + (i > n / 2 ? 12 : 0);
    const cv::Vec3d X = cv::Vec3d(5, -20, 10) + shift + u * kDir + (along[2] > 0 ? depth : -depth) * along + e(g) * N;
    o.push_back({cv::Vec3f(float(X[0]), float(X[1]), float(X[2])), 0.04f, 2, 0, 0, float(i)});
  }
  return o;
}
double angle(int k, int n) { return 1.5 + 0.25 * k / n; }   // a sweep of 14 deg
void station(LaserSheet& s, unsigned seed, int n = 120, cv::Vec3d shift = {0, 0, 0}) {
  for (int k = 0; k < n; ++k) { auto p = picture(angle(k, n), seed + unsigned(k), 300, shift); s.check(p); s.learn(p); }
}
}  // namespace

TEST(LaserAxis, FitsTheAxisAndFindsTheAngle) {
  std::vector<SheetPlane> pl;
  for (int k = 0; k < 100; ++k) { const auto p = own_plane(picture(angle(k, 100), unsigned(k))); ASSERT_TRUE(p); pl.push_back(*p); }
  const auto ax = fit_laser_axis(pl);
  ASSERT_TRUE(ax);
  EXPECT_GT(std::abs(ax->d.dot(kDir)), 0.9999);
  EXPECT_LT(ax->err_median_mm, 0.02);
  const auto p = picture(1.6, 999);
  const auto t = sheet_angle(*ax, p);
  ASSERT_TRUE(t);
  double sum = 0;
  for (const auto& q : p) sum += std::abs(sheet_distance(*ax, *t, cv::Vec3d(q.X[0], q.X[1], q.X[2])));
  EXPECT_LT(sum / double(p.size()), 0.03);
}
TEST(LaserAxis, NoAxisFromTooFewPlanesOrANarrowSweep) {
  std::vector<SheetPlane> few, narrow;
  for (int k = 0; k < 20; ++k) few.push_back(*own_plane(picture(angle(k, 20), unsigned(k))));
  for (int k = 0; k < 100; ++k) narrow.push_back(*own_plane(picture(1.5 + 0.0002 * k, unsigned(k))));
  EXPECT_FALSE(fit_laser_axis(few));
  EXPECT_FALSE(fit_laser_axis(narrow));
}
TEST(LaserAxis, AStraightLineHasNoPlaneOfItsOwn) {
  auto p = picture(1.6, 1);
  p.resize(140);   // before the step
  EXPECT_FALSE(own_plane(p));
}
TEST(LaserSheet, DropsAReflectionAndLowersTheWeightOffTheSheet) {
  LaserSheet s(0.3);
  station(s, 1);
  ASSERT_TRUE(s.fit());
  station(s, 1000);
  ASSERT_TRUE(s.trusted());
  auto p = picture(1.6, 5);
  p[105].weight = 0.002f;    // a weak point off the sheet does not get so light that the page takes it for glow
  p[120].weight = 0.0003f;   // and glow does not get heavier
  const cv::Vec3d e1 = cv::normalize(cv::Vec3d(0, 0, 1).cross(kDir)), N = std::cos(1.6) * e1 + std::sin(1.6) * kDir.cross(e1);
  for (int i = 0; i < 90; ++i) p[size_t(i)].X += cv::Vec3f(float(0.8 * N[0]), float(0.8 * N[1]), float(0.8 * N[2]));   // 30 % of the line
  for (int i = 100; i < 110; ++i) p[size_t(i)].X += cv::Vec3f(float(0.2 * N[0]), float(0.2 * N[1]), float(0.2 * N[2]));
  EXPECT_EQ(s.check(p), 90);
  ASSERT_EQ(p.size(), 210u);
  EXPECT_LT(p[14].weight, 0.01f);   // 0.2 mm off: kept, counts little
  EXPECT_FLOAT_EQ(p[15].weight, 0.001f);
  EXPECT_FLOAT_EQ(p[30].weight, 0.0003f);
  EXPECT_GT(p[100].weight, 0.02f);
}
TEST(LaserSheet, WithoutAnAxisNothingChanges) {
  LaserSheet s(0.3);
  auto p = picture(1.6, 5);
  p[3].X[2] += 20;
  EXPECT_EQ(s.check(p), 0);
  EXPECT_EQ(p.size(), 300u);
  EXPECT_FLOAT_EQ(p[3].weight, 0.04f);
}
TEST(LaserSheet, AMovedLaserIsNoticedAndLearnedAgain) {
  LaserSheet a(0.3);
  station(a, 1);
  ASSERT_TRUE(a.fit());
  const auto f = std::filesystem::temp_directory_path() / "laser_axis_test.json";
  a.save(f, "cal-1");
  LaserSheet other(0.3);
  other.load(f, "cal-2");   // another calibration
  EXPECT_FALSE(other.axis());
  LaserSheet s(0.3);
  s.load(f, "cal-1");
  ASSERT_TRUE(s.axis());
  const cv::Vec3d bump(3, 4, -6);
  int dropped = 0;
  for (int k = 0; k < 120; ++k) { auto p = picture(angle(k, 120), unsigned(k), 300, bump); dropped += s.check(p); s.learn(p); }
  EXPECT_EQ(dropped, 0);          // the old axis never cost a point
  EXPECT_FALSE(s.axis());
  ASSERT_TRUE(s.fit());
  station(s, 500, 60, bump);
  EXPECT_TRUE(s.trusted());
  std::ofstream(f) << "{ broken";
  LaserSheet b(0.3);
  EXPECT_NO_THROW(b.load(f, "cal-1"));
  EXPECT_FALSE(b.axis());
  std::filesystem::remove(f);
}
TEST(LaserSheet, ZeroSwitchesItOff) {
  LaserSheet s(0);
  station(s, 1);
  EXPECT_FALSE(s.fit());
}
