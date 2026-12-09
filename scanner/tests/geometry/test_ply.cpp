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
    "property float z\nproperty float weight\nproperty uchar source\nend_header\n";
}  // namespace

TEST(Ply, RoundTripThreePoints) {
  const std::vector<ProfilePoint> pts = {
      {{1.5f, -2.25f, 239.0f}, 0.111f, 2}, {{0, 0, 0}, 1.0f, 1}, {{-100.125f, 50.5f, 300.75f}, 0.05f, 2}};
  const auto f = tmp_file("three.ply");
  write_ply(f, pts);
  const std::string bytes = slurp(f);
  EXPECT_EQ(bytes.substr(0, kHeader3.size()), kHeader3);
  EXPECT_EQ(bytes.size(), kHeader3.size() + 3 * 17);
  const auto back = read_ply(f);
  ASSERT_EQ(back.size(), 3u);
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(back[i].X, pts[i].X);
    EXPECT_EQ(back[i].weight, pts[i].weight);
    EXPECT_EQ(back[i].source, pts[i].source);
  }
}

TEST(Ply, EmptyWritesHeaderOnly) {
  const auto f = tmp_file("empty.ply");
  write_ply(f, {});
  EXPECT_EQ(slurp(f),
            "ply\nformat binary_little_endian 1.0\ncomment source 0=cam0 1=cam1 2=both\nelement vertex 0\nproperty float x\nproperty float y\n"
            "property float z\nproperty float weight\nproperty uchar source\nend_header\n");
  EXPECT_TRUE(read_ply(f).empty());
}

TEST(Ply, ReadRejectsGarbage) {
  const auto f = tmp_file("bad.ply");
  { std::ofstream o(f); o << "hello\n"; }
  EXPECT_THROW(read_ply(f), std::runtime_error);
  EXPECT_THROW(read_ply(tmp_file("missing_does_not_exist.ply")), std::runtime_error);
}
