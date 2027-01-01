#include <gtest/gtest.h>
#include <cmath>
#include "laser/exposure.hpp"
#include "laser/peaks.hpp"
using namespace scanner;

TEST(Exposure, TheLimitFollowsTheNoise) {
  Image16 off(4, 1);
  off.data = {55, 80, 560, 1023};
  const Image16 g4 = light_limits(off, 4, 20), g1 = light_limits(off, 1, 20);
  EXPECT_EQ(g4.data[0], 20);
  EXPECT_EQ(g4.data[1], 20);
  EXPECT_NEAR(g4.data[2], 5 * 14.8, 2);   // measured on a white cloth: 13 to 15 counts
  EXPECT_GT(g4.data[3], g4.data[2]);
  EXPECT_NEAR(g1.data[2], 5 * 7.4, 2);
}

// A dim line on a black part, and a white cloth in the same rows whose noise is nearly as bright.
TEST(Exposure, TheNoiseOfABrightClothIsNoLaser) {
  Image16 off(300, 60, 65), on(300, 60, 65);
  for (int y = 0; y < 60; ++y)
    for (int x = 0; x < 300; ++x) {
      if (x >= 200) { off.at(x, y) = 560; on.at(x, y) = uint16_t(560 + ((x * 7 + y * 13) % 31 == 0 ? 45 : 0)); }
      const double d = x - 100.3;
      on.at(x, y) = uint16_t(on.at(x, y) + std::lround(40 * std::exp(-0.5 * d * d / 1.44)));
    }
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 1.5; p.threshold = 20; p.keep_doubtful = true;
  const Image16 limits = light_limits(off, 4, 20);
  const Peaks before = find_peaks(on, &off, p, LineAxis::Rows), now = find_peaks(on, &off, p, LineAxis::Rows, nullptr, &limits);
  int lost = 0;
  for (size_t y = 0; y < 60; ++y) {
    lost += before.reason[y] != Reason::Ok || std::fabs(before.pos[y] - 100.3) > 1;
    EXPECT_EQ(now.reason[y], Reason::Ok) << y;
    EXPECT_NEAR(now.pos[y], 100.3, 0.1) << y;
  }
  EXPECT_GT(lost, 50);
  EXPECT_THROW(find_peaks(on, nullptr, p, LineAxis::Rows, nullptr, &limits), std::invalid_argument);
}

static LineLight seen(double us, double gain, double per_ms, size_t n = 1000) {   // brightness 0.2 .. 1 of per_ms, clipped
  LineLight l{us, gain, {}};
  for (size_t i = 0; i < n; ++i) l.counts.push_back(std::min(per_ms * us / 1000 * gain * (0.2 + 0.8 * double(i) / double(n)), kClippedLight));
  return l;
}
TEST(Exposure, BlackGetsLightWhiteIsNotClipped) {
  const auto black = choose_exposure(seen(10000, 4, 10), seen(750, 4, 10), 11500);
  ASSERT_TRUE(black);
  EXPECT_DOUBLE_EQ(black->exposure_us, 11500);
  EXPECT_DOUBLE_EQ(black->gain, 4);
  EXPECT_NEAR(black->strong, 460, 10);
  const auto white = choose_exposure(seen(10000, 4, 130), seen(750, 4, 130), 11500);
  ASSERT_TRUE(white);
  EXPECT_NEAR(white->exposure_us, 5400, 200);
  EXPECT_DOUBLE_EQ(white->gain, 1);
  EXPECT_NEAR(white->strong, 700, 15);
  const auto grey = choose_exposure(seen(10000, 4, 30), seen(750, 4, 30), 11500);   // in between: the longest exposure, some gain
  ASSERT_TRUE(grey);
  EXPECT_DOUBLE_EQ(grey->exposure_us, 11500);
  EXPECT_NEAR(grey->gain, 2.0, 0.15);
}
TEST(Exposure, TooLittleSeenIsNoChoice) {
  EXPECT_FALSE(choose_exposure(seen(10000, 4, 10, 299), seen(750, 4, 10, 0), 11500));
  EXPECT_FALSE(choose_exposure({10000, 4, {}}, {750, 4, {}}, 11500));
}
