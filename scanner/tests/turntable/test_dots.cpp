#include <gtest/gtest.h>
#include <chrono>
#include "turntable/dot_detect.hpp"
#include "turntable/pose_solve.hpp"
#include "rig_fixture.hpp"
using namespace scanner;

TEST(Dots, DetectAllFindsTheVisibleDotsAtSubPixel) {
  const StereoModel m = testrig::stereo();
  const DotTable table = nominal_table({});
  const Rigid T = testrig::tt_pose(17.0);
  const Image16 img = testrig::render(m, 0, T, table);
  const auto t0 = std::chrono::steady_clock::now();
  const auto obs = detect_all(img, {});
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  int visible = 0, found = 0;
  double worst = 0, sum = 0;
  for (const TableDot& d : table.dots) {
    cv::Vec2d px;
    if (!dot_faces_camera(m, 0, d, T, 0.3) || !predict_dot_pixel(m, 0, d, T, 16, px)) continue;
    if (px[0] < 150 || px[1] < 60 || px[0] > 1290 || px[1] > 1028) continue;
    ++visible;
    const int before = found;
    for (const DotObs& o : obs) {
      const double e = std::hypot(o.u - px[0], o.v - px[1]);
      if (e < 3) { ++found; worst = std::max(worst, e); sum += e; break; }
    }
    if (found == before) std::printf("missed dot at %.1f %.1f\n", px[0], px[1]);
    
  }
  std::printf("detect_all: %zu blobs, %d/%d dots, mean err %.3f px, worst %.3f px, %.1f ms\n", obs.size(), found, visible,
              found ? sum / found : 0, worst, ms);
  EXPECT_GE(visible, 15);
  EXPECT_EQ(found, visible);
  EXPECT_LT(worst, 0.25);
}

TEST(Dots, RefineRejectsCutOffAndFlatWindows) {
  const StereoModel m = testrig::stereo();
  const DotTable table = nominal_table({});
  const Rigid T = testrig::tt_pose(0);
  const Image16 img = testrig::render(m, 0, T, table);
  const auto obs = detect_all(img, {});
  ASSERT_FALSE(obs.empty());
  DotObs o;
  EXPECT_TRUE(refine_blob(img, obs[0].u + 2, obs[0].v - 1, 24, {}, o));
  EXPECT_NEAR(o.u, obs[0].u, 0.15);
  EXPECT_FALSE(refine_blob(img, obs[0].u + 12, obs[0].v, 14, {}, o));   // dot runs out of the window
  EXPECT_FALSE(refine_blob(img, 5, 5, 20, {}, o));                      // window outside the image
  Image16 flat(200, 200, 70);
  EXPECT_FALSE(refine_blob(flat, 100, 100, 20, {}, o));
}

// A dot lit from one side is brighter there. Its center is where its outline says, not where most of the light is.
TEST(Dots, ADotBrighterOnOneSideKeepsItsCenter) {
  const double cu = 60.3, cv_ = 58.7, R = 9;
  Image16 img(120, 120, 60);
  for (int y = 0; y < 120; ++y)
    for (int x = 0; x < 120; ++x) {
      double sum = 0;
      for (int j = 0; j < 8; ++j)
        for (int i = 0; i < 8; ++i) {   // area sampling: a pixel on the rim is partly lit
          const double dx = x - 0.5 + (i + 0.5) / 8 - cu, dy = y - 0.5 + (j + 0.5) / 8 - cv_;
          if (dx * dx + dy * dy <= R * R) sum += 200 * (1 + 0.3 * dx / R);
        }
      img.data[size_t(y) * 120 + x] = uint16_t(std::lround(60 + sum / 64));
    }
  DotObs o;
  ASSERT_TRUE(refine_blob(img, 60, 59, 24, {}, o));
  EXPECT_NEAR(o.u, cu, 0.15);
  EXPECT_NEAR(o.v, cv_, 0.15);
}
