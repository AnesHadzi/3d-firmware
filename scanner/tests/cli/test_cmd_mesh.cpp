#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <unistd.h>
#include "calib/calib_file.hpp"
#include "cli/commands.hpp"
#include "geometry/ply.hpp"
namespace fs = std::filesystem;
using namespace scanner;
TEST(CmdMesh, WritesTheMeshAndWhichPointsWereKept) {
  char t[] = "/tmp/scanner_mesh_XXXXXX";
  const fs::path dir = mkdtemp(t);
  Config cfg;
  cfg.capture.calib_dir = (dir / "calib").string();
  fs::create_directories(cfg.capture.calib_dir);
  MeshCmdOptions o;
  o.scan = dir; o.out = dir / "mesh.bin";
  EXPECT_EQ(run_mesh(cfg, o), kExitNoCalib);
  CalibFile c;
  c.model.T = {-100, 0, 0};
  save_calib(fs::path(cfg.capture.calib_dir) / "calib.json", c);
  EXPECT_EQ(run_mesh(cfg, o), kExitNoCalib);   // no turntable
  c.turntable.emplace();
  c.turntable->rig_from_axis.R = cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1);   // the cameras look down on the disc from 300 mm
  c.turntable->rig_from_axis.t = {0, 0, 300};
  save_calib(fs::path(cfg.capture.calib_dir) / "calib.json", c);
  EXPECT_EQ(run_mesh(cfg, o), kExitFail);      // no poses
  std::ofstream(dir / "poses.csv") << "frame,valid,theta_deg,tilt_x_deg,tilt_y_deg,shift_x_mm,shift_y_mm,shift_z_mm\n0,1,0,0,0,0,0,0\n1,1,90,0,0,0,0,0\n";
  std::vector<ProfilePoint> pts;
  for (uint32_t f = 0; f < 2; f++) for (float x = -15; x <= 15; x += 0.2f) for (float y = -15; y <= 15; y += 0.2f) pts.push_back({{x, y, 10}, 0.01f, 2, f, 0, 0, {}});
  pts.push_back({{0, 0, 0.5f}, 0.01f, 2, 0, 0, 0, {}});   // the disc
  write_ply(dir / "scan.ply", pts);
  ASSERT_EQ(run_mesh(cfg, o), kExitOk);
  std::ifstream f(o.out, std::ios::binary);
  const std::string b(std::istreambuf_iterator<char>(f), {});
  ASSERT_GT(b.size(), 32u);
  EXPECT_EQ(b.substr(0, 8), kMeshMagic);
  uint32_t h[6];
  std::memcpy(h, b.data() + 8, 24);
  EXPECT_EQ(h[0], pts.size());
  EXPECT_EQ(h[1], pts.size() - 1);
  EXPECT_GT(h[3], 10000u);
  ASSERT_EQ(b.size(), 32 + size_t(h[2]) * 12 + size_t(h[3]) * 12 + (pts.size() + 7) / 8);
  const size_t last = pts.size() - 1, bits = 32 + size_t(h[2]) * 12 + size_t(h[3]) * 12;
  EXPECT_FALSE(b[bits + last / 8] >> (last % 8) & 1);
  EXPECT_TRUE(b[bits] & 1);
  float v[3];
  std::memcpy(v, b.data() + 32, 12);
  EXPECT_NEAR(v[2], 10, 0.05);
  EXPECT_EQ(h[5], 0u);
  for (const bool poisson : {false, true}) {   // half the size: about four times the triangles, at the same height (poisson: not finer than its points)
    uint32_t count[2];
    for (const int k : {0, 1}) {
      MeshCmdOptions s = o;
      s.poisson = poisson; s.size = (poisson ? 0.4 : 0.2) / (k ? 2 : 1); s.out = dir / "size.bin";
      ASSERT_EQ(run_mesh(cfg, s), kExitOk);
      std::ifstream sf(s.out, std::ios::binary);
      const std::string sb(std::istreambuf_iterator<char>(sf), {});
      std::memcpy(&count[k], sb.data() + 20, 4);
      std::memcpy(v, sb.data() + 32, 12);
      EXPECT_NEAR(v[2], 10, 0.05);
    }
    EXPECT_GT(count[1], count[0] * 2);
    EXPECT_LT(count[1], count[0] * 6);
  }
  o.align = true;   // the same with how the two stations were moved: 12 numbers each and the grip
  ASSERT_EQ(run_mesh(cfg, o), kExitOk);
  std::ifstream af(o.out, std::ios::binary);
  const std::string ab(std::istreambuf_iterator<char>(af), {});
  std::memcpy(h, ab.data() + 8, 24);
  EXPECT_EQ(h[5], 2u);
  const size_t moves = 32 + size_t(h[2]) * 12 + size_t(h[3]) * 12;
  ASSERT_EQ(ab.size(), moves + 2 * 48 + 4 + (pts.size() + 7) / 8);
  std::memcpy(v, ab.data() + moves, 12);
  EXPECT_NEAR(v[0], 1, 1e-3);
  EXPECT_NEAR(v[1], 0, 1e-2);
  fs::resize_file(dir / "scan.ply", fs::file_size(dir / "scan.ply") - 5);
  EXPECT_THROW(run_mesh(cfg, o), std::runtime_error);
  fs::remove_all(dir);
}
