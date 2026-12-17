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
