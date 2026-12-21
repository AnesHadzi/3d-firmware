#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <sstream>
#include "geometry/ply.hpp"
using namespace scanner;

namespace {
std::filesystem::path tmp_file(const std::string& name) {
  auto d = std::filesystem::temp_directory_path() / "scanner_test_ply";
  std::filesystem::create_directories(d);
  return d / name;
}
std::string slurp(const std::filesystem::path& f) {
  std::ifstream in(f, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}
const std::string kHeader3 =
    "ply\nformat binary_little_endian 1.0\ncomment source 0=cam0 1=cam1 2=both\nelement vertex 3\nproperty float x\nproperty float y\n"
    "property float z\nproperty float weight\nproperty uchar source\nproperty uint frame\nproperty float u\nproperty float v\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
}  // namespace

TEST(Ply, RoundTripThreePoints) {
  const std::vector<ProfilePoint> pts = {
      {{1.5f, -2.25f, 239.0f}, 0.111f, 2, 7, 100.5f, 20.25f, {200, 201, 202}}, {{0, 0, 0}, 1.0f, 1}, {{-100.125f, 50.5f, 300.75f}, 0.05f, 2, 9, 1.f, 2.f}};
  const auto f = tmp_file("three.ply");
  write_ply(f, pts);
  const std::string bytes = slurp(f);
  EXPECT_EQ(bytes.substr(0, kHeader3.size()), kHeader3);
  EXPECT_EQ(bytes.size(), kHeader3.size() + 3 * 32);
  const auto back = read_ply(f);
  ASSERT_EQ(back.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(back[i].X, pts[i].X);
    EXPECT_EQ(back[i].weight, pts[i].weight);
    EXPECT_EQ(back[i].source, pts[i].source);
    EXPECT_EQ(back[i].frame, pts[i].frame);
    EXPECT_EQ(back[i].u, pts[i].u);
    EXPECT_EQ(back[i].v, pts[i].v);
    EXPECT_EQ(back[i].color, pts[i].color);
  }
}

TEST(Ply, EmptyWritesHeaderOnly) {
  const auto f = tmp_file("empty.ply");
  write_ply(f, {});
  EXPECT_EQ(slurp(f),
            "ply\nformat binary_little_endian 1.0\ncomment source 0=cam0 1=cam1 2=both\nelement vertex 0\nproperty float x\nproperty float y\n"
            "property float z\nproperty float weight\nproperty uchar source\nproperty uint frame\nproperty float u\nproperty float v\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n");
  EXPECT_TRUE(read_ply(f).empty());
}

TEST(Ply, ReadRejectsGarbage) {
  const auto f = tmp_file("bad.ply");
  { std::ofstream o(f); o << "hello\n"; }
  EXPECT_THROW(read_ply(f), std::runtime_error);
  EXPECT_THROW(read_ply(tmp_file("missing_does_not_exist.ply")), std::runtime_error);
}

TEST(Ply, AppenderKeepsFileValidAfterEveryAppend) {
  const auto f = tmp_file("append.ply");
  PlyAppender a(f);
  EXPECT_TRUE(read_ply(f).empty());
  a.append({{{1, 2, 3}, 0.5f, 2, 0, 10.f, 20.f}});
  EXPECT_EQ(read_ply(f).size(), 1u);
  a.append({});
  a.append({{{4, 5, 6}, 0.25f, 1, 1, 11.f, 21.f}, {{7, 8, 9}, 1.f, 2, 1, 12.f, 22.f}});
  EXPECT_EQ(a.count(), 3u);
  const auto back = read_ply(f);
  ASSERT_EQ(back.size(), 3u);
  EXPECT_EQ(back[2].X, cv::Vec3f(7, 8, 9));
  EXPECT_EQ(back[2].frame, 1u);
}

TEST(Ply, AppenderContinuesAnExistingFileAndDropsATornTail) {
  const auto f = tmp_file("resume.ply");
  {
    PlyAppender a(f);
    a.append({{{1, 2, 3}, 0.5f, 2, 0, 10.f, 20.f}, {{4, 5, 6}, 0.25f, 1, 1, 11.f, 21.f}});
  }
  { std::ofstream o(f, std::ios::binary | std::ios::app); o << "half a record"; }   // a killed scan
  PlyAppender b(f, true);
  EXPECT_EQ(b.count(), 2u);
  b.append({{{7, 8, 9}, 1.f, 2, 2, 12.f, 22.f}});
  const auto back = read_ply(f);
  ASSERT_EQ(back.size(), 3u);
  EXPECT_EQ(back[1].X, cv::Vec3f(4, 5, 6));
  EXPECT_EQ(back[2].X, cv::Vec3f(7, 8, 9));
  PlyAppender fresh(f);   // without append the file starts over
  EXPECT_EQ(fresh.count(), 0u);
  PlyAppender missing(tmp_file("resume_new.ply"), true);   // append to a file that does not exist creates it
  EXPECT_EQ(missing.count(), 0u);
}
