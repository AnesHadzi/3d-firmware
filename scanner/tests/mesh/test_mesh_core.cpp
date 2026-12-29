#include <gtest/gtest.h>
#include <cmath>
#include <random>
#include <set>
#include "mesh/cells.hpp"
#include "mesh/mesh.hpp"
using namespace scanner::mesh;
namespace {
void add(Points& p, double x, double y, double z, uint32_t frame, float w = 0.01f) {
  p.pos.insert(p.pos.end(), {float(x), float(y), float(z)});
  p.w.push_back(w); p.src.push_back(2); p.frame.push_back(frame); p.id.push_back(uint32_t(p.id.size()));
}
// Four stations around the disc, 10 frames each; the cameras 250 mm away, 120 mm up.
Poses four_stations() {
  Poses s;
  for (uint32_t k = 0; k < 4; k++) {
    s.stations.push_back({k * 10, 10});
    const double a = k * M_PI / 2;
    for (int f = 0; f < 10; f++) for (const double side : {-0.1, 0.1}) s.cams.insert(s.cams.end(), {float(250 * std::cos(a + side)), float(250 * std::sin(a + side)), 120.f});
  }
  return s;
}
// A block of 40 x 40 x 20 mm standing on the disc, as the stations see it: the top by all, every side by the one before it.
Points block(double noise) {
  Points p;
  std::mt19937 g(1);
  std::normal_distribution<double> e(0, noise);
  for (uint32_t s = 0; s < 4; s++) {
    const double c = std::cos(s * M_PI / 2), d = std::sin(s * M_PI / 2);
    const auto put = [&](double x, double y, double z) { add(p, c * x - d * y, d * x + c * y, z, s * 10 + uint32_t(p.size() % 10)); };
    for (double u = -20; u <= 20; u += 0.2) for (double v = -20; v <= 20; v += 0.2) put(u, v, 20 + e(g));
    for (double u = -20; u <= 20; u += 0.2) for (double z = 1; z <= 20; z += 0.2) put(20 + e(g), u, z);
  }
  return p;
}
double off_block(const float* v) {   // distance to the block's surface, for points near it
  const double x = std::abs(v[0]) - 20, y = std::abs(v[1]) - 20, z = v[2] - 20, m = std::max({x, y, z});
  return m <= 0 ? -m : std::hypot(std::max(x, 0.0), std::max(y, 0.0), std::max(z, 0.0));
}
}  // namespace

TEST(MeshCells, NumbersCubesTheSameForAnyThreadCount) {
  Points p = block(0.05);
  const auto key = [&](size_t i) { return i % 7 ? cell_of(&p.pos[i * 3], 0.5) : kNoKey; };
  const Cells one(p.size(), 1, key), four(p.size(), 4, key);
  EXPECT_EQ(one.of, four.of);
  std::set<uint64_t> cubes;
  for (size_t i = 0; i < p.size(); i++) {
    if (i % 7 == 0) { EXPECT_EQ(one.of[i], kNone); continue; }
    cubes.insert(key(i));
    ASSERT_EQ(one.key(one.of[i]), key(i));
    ASSERT_EQ(one.find(key(i)), one.of[i]);
  }
  EXPECT_EQ(one.size(), cubes.size());
  EXPECT_EQ(one.find(cell_key(500, 500, 500)), kNone);
  EXPECT_EQ(one.find(one.key(0) + uint64_t(cell_step(0, 0, 40000))), kNone);
}

TEST(MeshParallel, ThrowsWhatAJobThrew) {
  EXPECT_THROW(parallel_jobs(4, 100, [](size_t j) { if (j == 50) throw std::runtime_error("x"); }), std::runtime_error);
}

TEST(MeshPoses, StationsAndCameras) {
  Rig rig;
  rig.stereo_R = rig.axis_R = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  rig.stereo_T = {-100, 0, 0};   // camera 1 sits at x = 100
  rig.axis_t = {0, 0, 300};
  const std::string head = "frame,t_ms,valid,theta_deg,tilt_x_deg,tilt_y_deg,shift_x_mm,shift_y_mm,shift_z_mm\n";
  const Poses p = read_poses(head + "0,1,1,0,0,0,0,0,0\n1,2,1,0,0,0,0,0,0\n2,3,0,0,0,0,0,0,0\n3,4,1,90,0,0,0,0,5\n4,5,1,90,0,", rig);
  ASSERT_EQ(p.stations.size(), 2u);
  EXPECT_EQ(p.stations[0].frames, 2u);
  EXPECT_EQ(p.stations[1].first_frame, 3u);
  ASSERT_EQ(p.cams.size(), 24u);
  EXPECT_NEAR(p.cams[2], -300, 1e-4);
  EXPECT_NEAR(p.cams[3], 100, 1e-4);
  EXPECT_TRUE(std::isnan(p.cams[12]));
  EXPECT_NEAR(p.cams[3 * 6 + 3], 0, 1e-4);      // turned by 90 degrees
  EXPECT_NEAR(p.cams[3 * 6 + 4], -100, 1e-4);
  EXPECT_NEAR(p.cams[3 * 6 + 5], -305, 1e-4);
  EXPECT_THROW(read_poses("a,b\n1,2\n", rig), std::runtime_error);
}

TEST(MeshCore, BlockComesOutFlatAndTheSameForAnyThreadCount) {
  Points p = block(0.05), q = p;
  Options o;
  o.threads = 1;
  const Mesh a = build(p, four_stations(), o);
  o.threads = 4;
  const Mesh b = build(q, four_stations(), o);
  EXPECT_EQ(p.id, q.id);
  EXPECT_EQ(a.verts, b.verts);
  EXPECT_EQ(a.tris, b.tris);
  ASSERT_GT(a.tris.size(), 100000u);
  double worst = 0, sum = 0, area = 0, up = 0;
  for (size_t i = 0; i < a.verts.size(); i += 3) { const double d = off_block(&a.verts[i]); worst = std::max(worst, d); sum += d; }
  EXPECT_LT(worst, 0.9);   // at a sharp edge the coarse grid reaches a little past the last points, as in web/mesh.js
  EXPECT_LT(sum / double(a.verts.size() / 3), 0.03);
  for (size_t t = 0; t < a.tris.size(); t += 3) {
    const float *x = &a.verts[a.tris[t] * 3], *y = &a.verts[a.tris[t + 1] * 3], *z = &a.verts[a.tris[t + 2] * 3];
    double u[3], w[3];
    for (int k = 0; k < 3; k++) { u[k] = y[k] - x[k]; w[k] = z[k] - x[k]; }
    const double nx = u[1] * w[2] - u[2] * w[1], ny = u[2] * w[0] - u[0] * w[2], nz = u[0] * w[1] - u[1] * w[0];
    area += std::hypot(nx, ny, nz) / 2;
    if (x[2] > 19.8 && nz > 0) up += nz / 2;
  }
  EXPECT_NEAR(area, 40 * 40 + 4 * 40 * 18.5, 150);
  EXPECT_NEAR(up, 1600, 60);   // the top looks up: triangles are turned the right way round
}

TEST(MeshCore, DropsWhatIsNotTheObject) {
  Points p = block(0.02);
  const size_t good = p.size();
  std::set<uint32_t> bad;
  const auto stray = [&](double x, double y, double z, uint32_t f, float w = 0.01f) { bad.insert(uint32_t(p.size())); add(p, x, y, z, f, w); };
  for (double u = -15; u < 15; u += 0.2) for (double v = 0; v < 6; v += 0.2) stray(u, v, 24, 3);         // a reflection above the top: the others look through it
  for (int i = 0; i < 60; i++) stray(60 + i, 0, 10, 5);                                                  // single points
  for (double u = 0; u < 3; u += 0.2) for (double v = 0; v < 3; v += 0.2) for (double w = 0; w < 1; w += 0.2) stray(-60 + u, v, 5 + w, 15);   // a speck
  for (double u = -20; u < 20; u += 0.05) stray(u, 0, 20.6, 25, 0.0001f);                                // the dim glow beside a bright surface
  Poses poses = four_stations();
  drop_reflections(p, poses, 4);
  filter(p, 1.5, 4);
  size_t left = 0;
  for (const uint32_t i : p.id) left += bad.count(i);
  EXPECT_EQ(left, 0u);
  EXPECT_GT(p.size(), good * 96 / 100);   // the sides start at 1 mm, the cut is at 1.5
}

TEST(MeshCore, KeepsADarkObject) {
  Points p = block(0.02);
  for (size_t i = 0; i < p.size(); i++) if (i % 10 < 7) p.w[i] = 0.0002f;
  const size_t n = p.size();
  filter(p, 0, 4);
  EXPECT_GT(p.size(), n * 999 / 1000);
}

TEST(MeshCore, NothingInNothingOut) {
  Points p;
  EXPECT_TRUE(build(p, four_stations()).tris.empty());
  for (int i = 0; i < 5; i++) add(p, i, 0, 10, 0);
  EXPECT_TRUE(build(p, four_stations()).tris.empty());
  Points one = block(0.02);   // no poses: no camera to look from
  EXPECT_TRUE(build(one, Poses{}).tris.empty());
}
