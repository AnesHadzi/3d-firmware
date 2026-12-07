#include <gtest/gtest.h>
#include <algorithm>
#include <random>
#include <set>
#include "geometry/plane.hpp"
using namespace scanner;

namespace {
Plane known_plane() {
  Plane p;
  p.n = cv::normalize(cv::Vec3d(0.866, 0.1, 0.5));
  p.d = 119.5;
  return p;
}
// Points on the plane with N(0, sigma) noise along the normal; first n_out are replaced by outliers.
std::vector<cv::Vec3d> noisy_points(const Plane& p, int n, double sigma, int n_out, uint64_t seed) {
  std::mt19937_64 rng(seed);
  std::uniform_real_distribution<double> u(-80, 80), off(1.0, 30.0);
  std::normal_distribution<double> g(0, sigma);
  const cv::Vec3d e1 = cv::normalize(p.n.cross(cv::Vec3d(0, 1, 0))), e2 = p.n.cross(e1);
  const cv::Vec3d c = p.n * p.d;
  std::vector<cv::Vec3d> out;
  for (int i = 0; i < n; ++i) {
    double h = g(rng);
    if (i < n_out) h = (i % 2 ? 1 : -1) * off(rng);
    out.push_back(c + u(rng) * e1 + u(rng) * e2 + h * p.n);
  }
  return out;
}
}  // namespace

TEST(Plane, SignedDistanceAndIntersect) {
  const Plane p = known_plane();
  const Ray r{{0, 0, 0}, cv::normalize(cv::Vec3d(0.1, -0.2, 1))};
  const auto X = intersect(r, p);
  ASSERT_TRUE(X);
  EXPECT_NEAR(signed_distance(p, *X), 0.0, 1e-12);
  EXPECT_NEAR(cv::norm((*X - r.o).cross(r.d)), 0.0, 1e-10);   // on the ray
  EXPECT_NEAR(signed_distance(p, p.n * (p.d + 2.0)), 2.0, 1e-12);
}

TEST(Plane, IntersectParallelOrBehindIsNullopt) {
  const Plane p = known_plane();
  const cv::Vec3d along = cv::normalize(p.n.cross(cv::Vec3d(0, 1, 0)));
  EXPECT_FALSE(intersect(Ray{{0, 0, 0}, along}, p));
  EXPECT_FALSE(intersect(Ray{{0, 0, 0}, -p.n}, p));   // plane is behind the origin
}

TEST(Plane, LsqRecoversNoisyPlane) {
  const Plane p = known_plane();
  const auto pts = noisy_points(p, 1000, 0.01, 0, 7);
  const Plane f = fit_plane_lsq(pts);
  EXPECT_LT(cv::norm(f.n - p.n), 1e-3);
  EXPECT_NEAR(f.d, p.d, 0.01);
  EXPECT_NEAR(f.rms_mm, 0.01, 0.002);
  EXPECT_EQ(f.n_points, 1000);
  EXPECT_GE(f.d, 0.0);
}

TEST(Plane, LsqOrientsNormalSoDIsNonNegative) {
  Plane p = known_plane();
  auto pts = noisy_points(p, 50, 0.0, 0, 3);
  const Plane f = fit_plane_lsq(pts);
  EXPECT_GT(f.n.dot(p.n), 0.999);
  EXPECT_THROW(fit_plane_lsq({{0, 0, 0}, {1, 0, 0}}), std::invalid_argument);
}

TEST(Plane, RansacRecoversPlaneWith30PercentOutliers) {
  const Plane p = known_plane();
  const int n = 1000, n_out = 300;
  const auto pts = noisy_points(p, n, 0.01, n_out, 11);
  const auto fit = fit_plane_ransac(pts, 0.05, 500, 42);
  ASSERT_TRUE(fit);
  EXPECT_LT(cv::norm(fit->plane.n - p.n), 1e-3);
  EXPECT_NEAR(fit->plane.d, p.d, 0.01);
  const std::set<int> in(fit->inliers.begin(), fit->inliers.end());
  int true_in_found = 0;
  for (int i = n_out; i < n; ++i) true_in_found += in.count(i) ? 1 : 0;
  EXPECT_GE(true_in_found, int(0.95 * (n - n_out)));
  for (int i = 0; i < n_out; ++i) EXPECT_EQ(in.count(i), 0u) << i;
  EXPECT_EQ(fit->plane.n_points, int(fit->inliers.size()));
}

TEST(Plane, RansacDeterministicForSeed) {
  const auto pts = noisy_points(known_plane(), 400, 0.02, 120, 5);
  const auto a = fit_plane_ransac(pts, 0.05, 200, 9), b = fit_plane_ransac(pts, 0.05, 200, 9);
  ASSERT_TRUE(a && b);
  EXPECT_EQ(a->plane.n, b->plane.n);
  EXPECT_EQ(a->plane.d, b->plane.d);
  EXPECT_EQ(a->inliers, b->inliers);
}

TEST(Plane, RansacTooFewPointsIsNullopt) {
  EXPECT_FALSE(fit_plane_ransac({}, 0.1, 100));
  EXPECT_FALSE(fit_plane_ransac({{0, 0, 0}, {1, 0, 0}}, 0.1, 100));
}
