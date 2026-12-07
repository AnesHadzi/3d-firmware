#include <gtest/gtest.h>
#include <cmath>
#include "../support/synthetic_rig.hpp"
#include "geometry/rays.hpp"
using namespace scanner;

static double angle(const cv::Vec3d& a, const cv::Vec3d& b) {
  return std::atan2(cv::norm(a.cross(b)), a.dot(b));
}

TEST(Rays, PixelDirsParallelToPointWithDistortion) {
  const auto rig = test::make_rig(true);
  const std::vector<cv::Vec3d> X = {{0, 0, 239}, {60, -40, 300}, {-80, 50, 250}, {10, 70, 200}};
  std::vector<cv::Point2d> px;
  for (const auto& x : X) px.push_back(project_cam0(rig.model, x));
  const auto d = pixel_dirs(rig.model.cam0, px);
  ASSERT_EQ(d.size(), X.size());
  for (size_t i = 0; i < X.size(); ++i) {
    EXPECT_LT(angle(d[i], X[i]), 1e-9) << i;
    EXPECT_NEAR(cv::norm(d[i]), 1.0, 1e-12);
  }
  EXPECT_TRUE(pixel_dirs(rig.model.cam0, {}).empty());
}

TEST(Rays, Cam1RayOriginAndDirection) {
  const auto rig = test::make_rig(true);
  const auto& m = rig.model;
  const cv::Vec3d X{20, -30, 260};
  const auto d1 = pixel_dirs(m.cam1, {project_cam1(m, X)});
  const Ray r = cam1_ray(m, d1[0]);
  const cv::Vec3d expect_o = -(m.R.t() * m.T);
  EXPECT_LT(cv::norm(r.o - expect_o), 1e-12);
  EXPECT_NEAR(cv::norm(r.o), 239.0, 1e-9);
  EXPECT_LT(angle(r.d, X - r.o), 1e-9);
  const Ray r0 = cam0_ray(cv::Vec3d(0, 0, 2));
  EXPECT_EQ(r0.o, cv::Vec3d(0, 0, 0));
  EXPECT_NEAR(cv::norm(r0.d), 1.0, 1e-15);
}

TEST(Rays, TriangulateExactRays) {
  const auto rig = test::make_rig(true);
  const auto& m = rig.model;
  for (const cv::Vec3d& X : {cv::Vec3d(0, 0, 239), cv::Vec3d(30, 50, 220), cv::Vec3d(-25, -60, 260)}) {
    const auto d0 = pixel_dirs(m.cam0, {project_cam0(m, X)});
    const auto d1 = pixel_dirs(m.cam1, {project_cam1(m, X)});
    const auto t = triangulate_midpoint(cam0_ray(d0[0]), cam1_ray(m, d1[0]));
    ASSERT_TRUE(t);
    EXPECT_LT(cv::norm(t->X - X), 1e-9);
    EXPECT_LT(t->gap_mm, 1e-9);
  }
}

TEST(Rays, TriangulateParallelRaysIsNullopt) {
  const Ray a{{0, 0, 0}, {0, 0, 1}}, b{{10, 0, 0}, {0, 0, 1}};
  EXPECT_FALSE(triangulate_midpoint(a, b));
}

TEST(Rays, TriangulateBehindCameraIsNullopt) {
  // Rays meet at (0, 0, -100): behind both origins.
  const Ray a{{0, 0, 0}, cv::normalize(cv::Vec3d(0, 0, 1))};
  const Ray b{{100, 0, 0}, cv::normalize(cv::Vec3d(1, 0, 1))};
  EXPECT_FALSE(triangulate_midpoint(a, b));
  // Meeting point in front of a but behind b.
  const Ray c{{100, 0, 0}, cv::normalize(cv::Vec3d(1, 0, -1))};
  EXPECT_FALSE(triangulate_midpoint(a, c));
  // Sanity: meeting in front of both.
  const Ray e{{100, 0, 0}, cv::normalize(cv::Vec3d(-1, 0, 1))};
  const auto t = triangulate_midpoint(a, e);
  ASSERT_TRUE(t);
  EXPECT_LT(cv::norm(t->X - cv::Vec3d(0, 0, 100)), 1e-9);
}
