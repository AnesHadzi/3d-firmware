#include <gtest/gtest.h>
#include <filesystem>
#include "geometry/ply.hpp"
#include "profile/point_merger.hpp"
using namespace scanner;

namespace {
ProfilePoint pt(float x, float y, float z, float w, uint8_t src = 2, uint32_t frame = 0) {
  ProfilePoint p{};
  p.X = {x, y, z}; p.weight = w; p.source = src; p.frame = frame;
  return p;
}
}  // namespace

TEST(PointMerger, NewCubesAreAppendedKnownOnesUpdateTheEarlierVertex) {
  PointMerger m(0.2);
  PointMerger::Batch a;
  m.add({pt(10.11f, 5.01f, 1.01f, 3, 2, 7), pt(50, 50, 50, 1)}, a);
  EXPECT_EQ(a.fresh.size(), 2u);
  EXPECT_TRUE(a.updated.empty());
  PointMerger::Batch b;
  m.add({pt(10.15f, 5.05f, 1.05f, 1, 0, 8), pt(80, 0, 0, 1)}, b);
  ASSERT_EQ(b.fresh.size(), 1u);   // only the new cube
  ASSERT_EQ(b.updated.size(), 1u);
  EXPECT_EQ(b.updated[0].first, 0u);
  const ProfilePoint& u = b.updated[0].second;
  EXPECT_NEAR(u.X[0], (3 * 10.11 + 1 * 10.15) / 4, 1e-4);
  EXPECT_NEAR(u.X[2], (3 * 1.01 + 1 * 1.05) / 4, 1e-4);
  EXPECT_FLOAT_EQ(u.weight, 4.0f);
  EXPECT_EQ(u.source, 2);   // of the heaviest
  EXPECT_EQ(u.frame, 7u);
  EXPECT_EQ(m.size(), 3u);
}

TEST(PointMerger, TwoPointsOfOneNewCubeInOneCallGiveOneVertexAndRepeatedUpdatesCollapse) {
  PointMerger m(0.2);
  PointMerger::Batch a;
  m.add({pt(10.11f, 0, 0, 1), pt(10.15f, 0, 0, 1)}, a);
  ASSERT_EQ(a.fresh.size(), 1u);
  EXPECT_NEAR(a.fresh[0].X[0], 10.13, 1e-4);
  PointMerger::Batch b;
  m.add({pt(10.12f, 0, 0, 1), pt(10.14f, 0, 0, 1)}, b);
  EXPECT_TRUE(b.fresh.empty());
  ASSERT_EQ(b.updated.size(), 1u);
  EXPECT_FLOAT_EQ(b.updated[0].second.weight, 4.0f);
}

TEST(PointMerger, AveragingRepeatedHitsShrinksTheNoise) {
  PointMerger m(0.2);
  unsigned s = 12345;
  auto rnd = [&] { s = s * 1664525u + 1013904223u; return float(s >> 8) / float(1 << 24) - 0.5f; };
  PointMerger::Batch all;
  for (int i = 0; i < 400; ++i) {
    PointMerger::Batch b;
    m.add({pt(10.1f + 0.04f * rnd(), 0.1f, 0.1f, 1)}, b);
    if (!b.fresh.empty()) all.fresh = b.fresh;
    if (!b.updated.empty()) all.updated = b.updated;
  }
  EXPECT_EQ(m.size(), 1u);
  EXPECT_NEAR(all.updated.back().second.X[0], 10.1, 0.005);
}

TEST(PointMerger, UpdatesGoIntoTheFileInPlace) {
  const auto f = std::filesystem::temp_directory_path() / "merger_update_test.ply";
  PlyAppender ply(f);
  PointMerger m(0.2);
  PointMerger::Batch a;
  m.add({pt(10.11f, 0, 0, 1), pt(50, 0, 0, 1)}, a);
  ply.append(a.fresh);
  PointMerger::Batch b;
  m.add({pt(10.15f, 0, 0, 1)}, b);
  ply.update(b.updated);
  const auto back = read_ply(f);
  ASSERT_EQ(back.size(), 2u);
  EXPECT_NEAR(back[0].X[0], 10.13, 1e-4);
  EXPECT_FLOAT_EQ(back[0].weight, 2.0f);
  EXPECT_FLOAT_EQ(back[1].X[0], 50.0f);
  std::filesystem::remove(f);
}

TEST(PointMerger, NoiseAcrossAGridEdgeAndAdjacentRowsDoNotSpawnPoints) {
  PointMerger m(0.4);
  unsigned s = 777;
  auto rnd = [&] { s = s * 1664525u + 1013904223u; return float(s >> 8) / float(1 << 24) - 0.5f; };
  for (int pass = 0; pass < 200; ++pass) {   // the disc stands still: the same 5 points again and again, +-0.1 mm noise
    for (int k = 0; k < 5; ++k) {
      PointMerger::Batch b;
      m.add({pt(12.0f + 0.2f * rnd(), 0.4f * float(k) + 0.2f * rnd(), 0.2f * rnd(), 1)}, b);   // 12.0 and 0.0 sit on cube edges
    }
  }
  EXPECT_LE(m.size(), 6u);   // 5 spots 0.4 mm apart; a spot may claim a neighbor's hits but never grows without bound
  EXPECT_GE(m.size(), 3u);
}

TEST(PointMerger, ASurfaceFurtherThanTheRadiusStaysSeparate) {
  PointMerger m(0.4);
  PointMerger::Batch b;
  m.add({pt(1, 1, 1, 1), pt(1.5f, 1, 1, 1), pt(1, 1.9f, 1, 1)}, b);
  EXPECT_EQ(m.size(), 3u);
}
