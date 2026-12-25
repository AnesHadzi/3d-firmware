#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "turntable/dot_log.hpp"
#include "rig_fixture.hpp"
using namespace scanner;

TEST(DotLog, AveragesADotOverTheFramesAndSaysHowFarItIsFromThePose) {
  const StereoModel m = testrig::stereo();
  const DotTable table = nominal_table({});
  const Rigid T = testrig::tt_pose(20);
  int idx = 0;
  while (!dot_faces_camera(m, 0, table.dots[size_t(idx)], T, 0.5)) ++idx;
  cv::Vec2d px;
  ASSERT_TRUE(predict_dot_pixel(m, 0, table.dots[size_t(idx)], T, 8, px));
  const DotMeas a{0, idx, px[0] + 0.3, px[1] - 0.2, 0.8}, b{0, idx, px[0] + 0.1, px[1], 1.0};
  const auto rows = dot_sights(m, table, T, {{{a}, {a}}, {{b}, {}}}, 8);   // the second frame's fit rejected it
  ASSERT_EQ(rows.size(), 1u);
  EXPECT_EQ(rows[0].cam, 0);
  EXPECT_EQ(rows[0].dot, idx);
  EXPECT_NEAR(rows[0].u, px[0] + 0.2, 1e-9);
  EXPECT_NEAR(rows[0].du, 0.2, 1e-9);
  EXPECT_NEAR(rows[0].dv, -0.1, 1e-9);
  EXPECT_NEAR(rows[0].ratio, 0.9, 1e-9);
  EXPECT_EQ(rows[0].frames, 2);
  EXPECT_EQ(rows[0].used, 1);
}

TEST(DotLog, WritesOneHeaderAndAppendsTheNextRuns) {
  const auto f = std::filesystem::temp_directory_path() / "scanner_dot_log_test.csv";
  const std::vector<DotSight> rows{{1, 7, 100.5, 200.25, 0.1, -0.2, 0.9, 30, 29}};
  write_dot_log(f, 1, false, rows);
  write_dot_log(f, 2, true, rows);
  std::ifstream in(f);
  std::string l;
  std::vector<std::string> lines;
  while (std::getline(in, l)) lines.push_back(l);
  std::filesystem::remove(f);
  ASSERT_EQ(lines.size(), 3u);
  EXPECT_EQ(lines[0], "run,cam,dot,u,v,du,dv,ratio,frames,used");
  EXPECT_EQ(lines[1], "1,1,7,100.500,200.250,0.100,-0.200,0.900,30,29");
  EXPECT_EQ(lines[2].substr(0, 6), "2,1,7,");
}
