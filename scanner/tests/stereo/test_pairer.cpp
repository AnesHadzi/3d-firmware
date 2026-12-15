#include <gtest/gtest.h>
#include "stereo/pairer.hpp"
using namespace scanner;
namespace {
Frame fr(int cam, int64_t ts, uint32_t seq = 0) { Frame f; f.cam = cam; f.ts_ns = ts; f.sequence = seq; return f; }
constexpr int64_t P = 100'000'000;   // 10 fps period
}  // namespace

TEST(Pairer, InOrderFramesPair) {
  Pairer p(1'000'000);
  for (int k = 0; k < 3; ++k) { p.push(fr(0, k * P, k)); p.push(fr(1, k * P + 20'000, k)); }
  for (int k = 0; k < 3; ++k) {
    auto pr = p.pop();
    ASSERT_TRUE(pr);
    EXPECT_EQ(pr->f0.sequence, uint32_t(k));
    EXPECT_EQ(pr->f1.sequence, uint32_t(k));
    EXPECT_EQ(pr->dt_ns(), 20'000);
  }
  EXPECT_FALSE(p.pop());
  EXPECT_EQ(p.stats().pairs, 3);
  EXPECT_EQ(p.stats().dropped0, 0);
  EXPECT_EQ(p.stats().dropped1, 0);
}

TEST(Pairer, ToleranceBoundary) {
  Pairer p(1000);
  p.push(fr(0, 0)); p.push(fr(1, 1000));
  EXPECT_TRUE(p.pop());                     // = tol pairs
  p.push(fr(0, P)); p.push(fr(1, P - 1000));
  EXPECT_TRUE(p.pop());                     // negative dt, = tol pairs
  p.push(fr(0, 2 * P)); p.push(fr(1, 2 * P + 1001));
  EXPECT_FALSE(p.pop());                    // tol + 1 ns does not
  EXPECT_EQ(p.stats().pairs, 2);
  EXPECT_EQ(p.stats().dropped0, 1);         // cam0 head was older
}

TEST(Pairer, MissingCam1FrameDropsOlderCam0AndContinues) {
  Pairer p(1'000'000);
  for (int k = 0; k < 5; ++k) {
    p.push(fr(0, k * P, k));
    if (k != 2) p.push(fr(1, k * P + 15'000, k));
  }
  std::vector<uint32_t> seqs;
  while (auto pr = p.pop()) { EXPECT_EQ(pr->f0.sequence, pr->f1.sequence); seqs.push_back(pr->f0.sequence); }
  EXPECT_EQ(seqs, (std::vector<uint32_t>{0, 1, 3, 4}));
  EXPECT_EQ(p.stats().dropped0, 1);
  EXPECT_EQ(p.stats().dropped1, 0);
  EXPECT_EQ(p.stats().pairs, 4);
}

TEST(Pairer, MissingCam0FrameDropsCam1) {
  Pairer p(1'000'000);
  p.push(fr(1, 0)); p.push(fr(1, P)); p.push(fr(0, P + 10));
  ASSERT_TRUE(p.pop());
  EXPECT_EQ(p.stats().dropped1, 1);
}

TEST(Pairer, TracksMaxAbsDt) {
  Pairer p(1'000'000);
  p.push(fr(0, 0)); p.push(fr(1, 20'000));
  p.push(fr(0, P)); p.push(fr(1, P - 70'000));
  p.push(fr(0, 2 * P)); p.push(fr(1, 2 * P + 30'000));
  while (p.pop()) {}
  EXPECT_EQ(p.stats().max_abs_dt_ns, 70'000);
}

TEST(Pairer, InterleavedArrivalCam1First) {
  Pairer p(1'000'000);
  p.push(fr(1, 20'000, 0));
  EXPECT_FALSE(p.pop());
  p.push(fr(1, P + 20'000, 1));
  EXPECT_FALSE(p.pop());
  p.push(fr(0, 0, 0));
  auto a = p.pop(); ASSERT_TRUE(a); EXPECT_EQ(a->f1.sequence, 0u);
  EXPECT_FALSE(p.pop());
  p.push(fr(0, P, 1));
  auto b = p.pop(); ASSERT_TRUE(b); EXPECT_EQ(b->f1.sequence, 1u);
  EXPECT_EQ(p.stats().dropped0 + p.stats().dropped1, 0);
}

TEST(Pairer, ResetClearsQueuesAndStats) {
  Pairer p(1000);
  p.push(fr(0, 0)); p.push(fr(1, 0)); p.pop(); p.push(fr(0, P));
  p.reset();
  EXPECT_EQ(p.stats().pairs, 0);
  p.push(fr(1, 5));
  p.push(fr(0, 0));
  EXPECT_TRUE(p.pop());   // the old cam0 frame at P is gone
}

TEST(Pairer, StalledCameraDoesNotGrowTheOtherQueueWithoutLimit) {
  Pairer p(1'000'000);
  for (int k = 0; k < 100; ++k) p.push(fr(0, k * P, k));   // cam1 never delivers
  EXPECT_FALSE(p.pop());
  EXPECT_EQ(p.stats().dropped0, 92);   // only the newest 8 are kept
  p.push(fr(1, 99 * P + 10'000, 99));  // cam1 comes back: the newest cam0 frame still pairs
  auto pr = p.pop();
  ASSERT_TRUE(pr);
  EXPECT_EQ(pr->f0.sequence, 99u);
}
