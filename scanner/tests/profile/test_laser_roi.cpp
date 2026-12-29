#include <gtest/gtest.h>
#include <cmath>
#include "../support/synthetic_rig.hpp"
#include "geometry/rays.hpp"
#include "profile/laser_roi.hpp"
using namespace scanner;
using scanner::test::make_rig;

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
    for (int row = last + 2; row < h; row += 7) { EXPECT_EQ(roi.hi[size_t(row)], roi.lo[size_t(row)]) << "cam " << cam << " row " << row; }
    // columns as lines: kept between the edges, from row 0 down to the lowest edge; empty outside
    const LaserRoi cols = make_disc_roi(rig.model, cam, LineAxis::Cols, rim, margin);
    ASSERT_EQ(int(cols.lo.size()), rig.model.cam0.size.width);
    const int cmid = int(std::lround((x0 + x1) / 2));
    EXPECT_EQ(cols.lo[size_t(cmid)], 0);
    EXPECT_EQ(cols.hi[size_t(cmid)], std::min(h, int(y1 + margin) + 1));
    if (x0 - margin - 2 >= 0) { EXPECT_EQ(cols.hi[size_t(x0 - margin - 2)], cols.lo[size_t(x0 - margin - 2)]); }
  }
}
