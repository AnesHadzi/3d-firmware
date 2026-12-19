#include <gtest/gtest.h>
#include <cmath>
#include "../support/synthetic_rig.hpp"
#include "profile/laser_roi.hpp"
using namespace scanner;
using scanner::test::make_rig;
using scanner::test::plane_points;

TEST(LaserRoi, ContainsEveryPointOfThePlaneInTheDepthRange) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 300);
  for (int cam = 0; cam < 2; ++cam) {
    const LaserRoi roi = make_laser_roi(rig.model, rig.plane, cam, LineAxis::Rows, 100, 400, 10);
    ASSERT_EQ(roi.lo.size(), size_t(rig.model.cam0.size.height));
    for (const auto& x : X) {
      const cv::Point2d p = cam == 0 ? project_cam0(rig.model, x) : project_cam1(rig.model, x);
      const int row = int(std::lround(p.y));
      if (row < 0 || row >= int(roi.lo.size()) || p.x < 0 || p.x >= rig.model.cam0.size.width) continue;
      EXPECT_LE(roi.lo[size_t(row)], p.x) << "cam " << cam << " row " << row;
      EXPECT_GT(roi.hi[size_t(row)], p.x) << "cam " << cam << " row " << row;
    }
  }
}

TEST(LaserRoi, ShrinksWithTheDepthRangeAndIsEmptyWhereThePlaneIsNotInIt) {
  const auto rig = make_rig();
  auto widest = [&](double z0, double z1) {
    const LaserRoi roi = make_laser_roi(rig.model, rig.plane, 0, LineAxis::Rows, z0, z1, 10);
    int w = 0;
    for (size_t i = 0; i < roi.lo.size(); ++i) w = std::max(w, roi.hi[i] - roi.lo[i]);
    return w;
  };
  EXPECT_LT(widest(230, 250), widest(100, 400));
  EXPECT_LT(widest(230, 250), 300);
  EXPECT_EQ(widest(0, 1), 0);   // nothing of the plane is that close
}

TEST(LaserRoi, AVolumeKeepsItsPointsAndLeavesOutTheRest) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 300);
  // a cylinder along the rig's z axis through the middle of the plane points
  cv::Vec3d mid(0, 0, 0);
  for (const auto& x : X) mid += cv::Vec3d(x[0], x[1], x[2]);
  mid *= 1.0 / double(X.size());
  const double r = 30;
  auto inside = [&](const cv::Vec3d& p) { return std::hypot(p[0] - mid[0], p[1] - mid[1]) <= r; };
  for (int cam = 0; cam < 2; ++cam) {
    const LaserRoi roi = make_laser_roi(rig.model, rig.plane, cam, LineAxis::Rows, inside, 10);
    const LaserRoi slab = make_laser_roi(rig.model, rig.plane, cam, LineAxis::Rows, 100, 400, 10);
    EXPECT_LT(roi_area_share(roi, rig.model.cam0.size.width), roi_area_share(slab, rig.model.cam0.size.width)) << "cam " << cam;
    int kept = 0, outside_seen = 0;
    for (const auto& x : X) {
      const cv::Point2d p = cam == 0 ? project_cam0(rig.model, x) : project_cam1(rig.model, x);
      const int row = int(std::lround(p.y));
      if (row < 0 || row >= int(roi.lo.size()) || p.x < 0 || p.x >= rig.model.cam0.size.width) continue;
      const bool in = p.x >= roi.lo[size_t(row)] && p.x < roi.hi[size_t(row)];
      if (inside(cv::Vec3d(x[0], x[1], x[2]))) { EXPECT_TRUE(in) << "a point of the volume is outside the ROI, cam " << cam; ++kept; }
      else if (!in) ++outside_seen;
    }
    EXPECT_GT(kept, 0);
    EXPECT_GT(outside_seen, 0) << "the ROI should leave out part of the plane";
  }
}

TEST(LaserRoi, DiscRoiCutsLeftRightAndBelowButNotAbove) {
  const auto rig = make_rig();
  const cv::Vec3d mid = rig.aim_point;   // a disc edge (ring of 40 mm radius) around the aimed point, in the plane across the view
  std::vector<cv::Vec3d> rim, inside;
  for (int k = 0; k < 72; ++k) {
    const double a = 2 * M_PI * k / 72;
    rim.push_back(mid + cv::Vec3d(40 * std::cos(a), 40 * std::sin(a), 0));
    inside.push_back(mid + cv::Vec3d(20 * std::cos(a), 20 * std::sin(a), 0));
  }
  const double margin = 6;
  for (int cam = 0; cam < 2; ++cam) {
    auto px = [&](const cv::Vec3d& X) { return cam == 0 ? project_cam0(rig.model, X) : project_cam1(rig.model, X); };
    double x0 = 1e9, x1 = -1e9, y1 = -1e9;   // pixel box of the rim
    for (const auto& X : rim) { const cv::Point2d p = px(X); x0 = std::min(x0, p.x); x1 = std::max(x1, p.x); y1 = std::max(y1, p.y); }
    const LaserRoi roi = make_disc_roi(rig.model, cam, LineAxis::Rows, rim, margin);
    const int h = rig.model.cam0.size.height;
    ASSERT_EQ(int(roi.lo.size()), h);
    // everything on and inside the disc is kept
    for (const auto& X : inside) {
      const cv::Point2d p = px(X);
      const int row = int(std::lround(p.y));
      ASSERT_TRUE(row >= 0 && row < h);
      EXPECT_LE(roi.lo[size_t(row)], p.x); EXPECT_GT(roi.hi[size_t(row)], p.x);
    }
    // from the top row down to the lowest rim row the range is the disc's left to right edge; nothing above is cut
    const int last = int(y1 + margin);
    for (int row : {0, 1, h / 8, last}) {
      ASSERT_LT(row, h);
      EXPECT_EQ(roi.lo[size_t(row)], std::max(0, int(x0 - margin))) << "cam " << cam << " row " << row;
      EXPECT_EQ(roi.hi[size_t(row)], std::min(rig.model.cam0.size.width, int(x1 + margin) + 1)) << "cam " << cam << " row " << row;
    }
    // below the lowest edge (plus the margin) nothing is searched
    if (last + 2 < h) for (int row = last + 2; row < h; row += 7) EXPECT_EQ(roi.hi[size_t(row)], roi.lo[size_t(row)]) << "cam " << cam << " row " << row;
    // columns as lines: kept between the edges, from row 0 down to the lowest edge; empty outside
    const LaserRoi cols = make_disc_roi(rig.model, cam, LineAxis::Cols, rim, margin);
    ASSERT_EQ(int(cols.lo.size()), rig.model.cam0.size.width);
    const int cmid = int(std::lround((x0 + x1) / 2));
    EXPECT_EQ(cols.lo[size_t(cmid)], 0);
    EXPECT_EQ(cols.hi[size_t(cmid)], std::min(h, int(y1 + margin) + 1));
    if (x0 - margin - 2 >= 0) EXPECT_EQ(cols.hi[size_t(x0 - margin - 2)], cols.lo[size_t(x0 - margin - 2)]);
  }
}
