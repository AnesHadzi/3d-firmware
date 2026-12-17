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
