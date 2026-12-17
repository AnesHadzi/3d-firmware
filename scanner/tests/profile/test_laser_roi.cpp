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

TEST(LaserRoi, VolumeRoiCoversTheWholeVolumeWithoutAPlane) {
  const auto rig = make_rig();
  // a ball of points 40 mm in radius around a point in front of the cameras, as a ring outline of its rim
  const cv::Vec3d mid(0, 0, 250);
  std::vector<cv::Vec3d> outline;
  for (int k = 0; k < 72; ++k) {
    const double a = 2 * M_PI * k / 72;
    for (double z : {-40.0, 40.0}) outline.push_back(mid + cv::Vec3d(40 * std::cos(a), 40 * std::sin(a), z));
  }
  for (int cam = 0; cam < 2; ++cam) {
    const LaserRoi roi = make_volume_roi(rig.model, cam, LineAxis::Rows, outline, 5);
    ASSERT_EQ(roi.lo.size(), size_t(rig.model.cam0.size.height));
    const double share = roi_area_share(roi, rig.model.cam0.size.width);
    EXPECT_GT(share, 0.01);
    EXPECT_LT(share, 0.6);
    int checked = 0;
    for (double fr : {0.0, 0.3, 0.7, 1.0}) {   // points inside the volume, on rays from the axis
      for (int k = 0; k < 24; ++k) {
        const double a = 2 * M_PI * k / 24;
        const cv::Vec3d X = mid + cv::Vec3d(fr * 35 * std::cos(a), fr * 35 * std::sin(a), (k % 3 - 1) * 35.0);
        const cv::Point2d p = cam == 0 ? project_cam0(rig.model, X) : project_cam1(rig.model, X);
        const int row = int(std::lround(p.y));
        if (row < 0 || row >= int(roi.lo.size())) continue;
        EXPECT_LE(roi.lo[size_t(row)], p.x) << "cam " << cam << " row " << row;
        EXPECT_GT(roi.hi[size_t(row)], p.x) << "cam " << cam << " row " << row;
        ++checked;
      }
    }
    EXPECT_GT(checked, 50);
  }
}
