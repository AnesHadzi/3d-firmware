// A closed, smooth surface through all points (screened Poisson, Kazhdan and Hoppe 2013, third_party/poisson), cut back to where points are.
// Each point needs a direction: that of the plane through its neighbors, on the side of the cameras that saw it.
#include <algorithm>
#include <cmath>
#include <memory>
#include "PreProcessor.h"
#include "Reconstructors.h"
#include "mesh/cells.hpp"
#include "mesh/mesh.hpp"
#include "mesh/parallel.hpp"
#include "mesh/rigid.hpp"
namespace scanner::mesh {
namespace {
using PR = PoissonRecon::Reconstructor::Poisson;
struct Sample { float p[3], n[3]; };
struct In final : PoissonRecon::Reconstructor::InputOrientedSampleStream<float, 3> {
  explicit In(const std::vector<Sample>& s) : s_(s) {}
  void reset() override { at_ = 0; }
  bool read(PoissonRecon::Point<float, 3>& p, PoissonRecon::Point<float, 3>& n) override {
    if (at_ == s_.size()) return false;
    for (unsigned k = 0; k < 3; k++) { p[k] = s_[at_].p[k]; n[k] = s_[at_].n[k]; }
    at_++;
    return true;
  }
 private:
  const std::vector<Sample>& s_;
  size_t at_ = 0;
};
struct Verts final : PoissonRecon::Reconstructor::OutputLevelSetVertexStream<float, 3> {
  explicit Verts(std::vector<float>& v) : v_(v) {}
  size_t size() const override { return v_.size() / 3; }
  size_t write(const PoissonRecon::Point<float, 3>& p, const PoissonRecon::Point<float, 3>&, const float&) override { for (unsigned k = 0; k < 3; k++) v_.push_back(p[k]); return v_.size() / 3 - 1; }
 private:
  std::vector<float>& v_;
};
struct Faces final : PoissonRecon::Reconstructor::OutputFaceStream<2> {
  explicit Faces(std::vector<uint32_t>& t) : t_(t) {}
  size_t size() const override { return t_.size() / 3; }
  size_t write(const std::vector<PoissonRecon::node_index_type>& f) override { for (size_t k = 0; k < 3; k++) t_.push_back(uint32_t(f[k])); return t_.size() / 3 - 1; }
 private:
  std::vector<uint32_t>& t_;
};
// The unit direction in which a set of points is thinnest: the smallest eigenvector of their spread (Jacobi); false if they are no surface.
bool thinnest(double a[3][3], double n[3]) {
  double v[3][3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  for (int sweep = 0; sweep < 12; sweep++) {
    if (std::abs(a[0][1]) + std::abs(a[0][2]) + std::abs(a[1][2]) < 1e-12) break;
    for (int p = 0; p < 2; p++) for (int q = p + 1; q < 3; q++) {
      if (a[p][q] == 0) continue;
      const double th = (a[q][q] - a[p][p]) / (2 * a[p][q]), t = (th >= 0 ? 1 : -1) / (std::abs(th) + std::sqrt(th * th + 1)), c = 1 / std::sqrt(t * t + 1), s = t * c;
      for (int k = 0; k < 3; k++) { const double x = a[k][p], y = a[k][q]; a[k][p] = c * x - s * y; a[k][q] = s * x + c * y; }
      for (int k = 0; k < 3; k++) { const double x = a[p][k], y = a[q][k]; a[p][k] = c * x - s * y; a[q][k] = s * x + c * y; }
      for (int k = 0; k < 3; k++) { const double x = v[k][p], y = v[k][q]; v[k][p] = c * x - s * y; v[k][q] = s * x + c * y; }
    }
  }
  int o[3] = {0, 1, 2};
  std::sort(o, o + 3, [&](int x, int y) { return a[x][x] < a[y][y]; });
  for (int k = 0; k < 3; k++) n[k] = v[k][o[0]];
  return a[o[1]][o[1]] > 0.1 * a[o[2]][o[2]];   // a single laser line has no direction of its own
}
}  // namespace

Mesh poisson(const Points& p, const std::vector<float>& cams, const Options& o) {
  const double cell = o.poisson_cell / 2;   // the points are averaged in cubes of half the grid
  const size_t n = p.size();
  const auto usable = [&](size_t i) { return p.src[i] == 2 && p.w[i] > 0 && size_t(p.frame[i]) * 6 + 5 < cams.size() && std::isfinite(cams[size_t(p.frame[i]) * 6]); };
  const Cells cells(n, o.threads, [&](size_t i) { return usable(i) ? cell_of(&p.pos[i * 3], cell) : kNoKey; });
  const size_t m = cells.size();
  Mesh out;
  if (m < 100) return out;
  struct Mean { float p[3], d[3], n; };
  std::vector<Mean> mean(m);
  for (size_t i = 0; i < n; i++) {
    if (cells.of[i] == kNone) continue;
    Mean& c = mean[cells.of[i]];
    const float* q = &p.pos[i * 3]; const float* a = &cams[size_t(p.frame[i]) * 6];
    float d[3], l = 0;
    for (int k = 0; k < 3; k++) { d[k] = (a[k] + a[k + 3]) / 2 - q[k]; l += d[k] * d[k]; }
    l = std::sqrt(l);
    c.n++;
    for (int k = 0; k < 3; k++) { c.p[k] += (q[k] - c.p[k]) / c.n; c.d[k] += d[k] / l; }
  }
  const int reach = int(std::ceil(o.poisson_reach / cell));
  const double r2 = o.poisson_reach * o.poisson_reach;
  std::vector<Sample> s(m);
  std::vector<uint8_t> ok(m);
  parallel_range(o.threads, m, [&](size_t begin, size_t end) {
    for (size_t i = begin; i < end; i++) {
      const Mean& c = mean[i];
      const uint64_t key = cells.key(uint32_t(i));
      double w = 0, x[3] = {}, xx[3][3] = {};
      int count = 0;
      for (int a = -reach; a <= reach; a++) for (int b = -reach; b <= reach; b++) for (int e = -reach; e <= reach; e++) {
        const uint32_t j = cells.find(key + uint64_t(cell_step(a, b, e)));
        if (j == kNone) continue;
        const Mean& q = mean[j];
        double d[3], l = 0;
        for (int k = 0; k < 3; k++) { d[k] = double(q.p[k]) - c.p[k]; l += d[k] * d[k]; }
        if (l > r2 || q.d[0] * c.d[0] + q.d[1] * c.d[1] + q.d[2] * c.d[2] < 0) continue;   // the other side of a thin wall
        const double g = q.n * (1 - l / r2);
        w += g; count++;
        for (int k = 0; k < 3; k++) { x[k] += g * d[k]; for (int h = 0; h < 3; h++) xx[k][h] += g * d[k] * d[h]; }
      }
      if (count < 6 || !(w > 0)) continue;
      for (int k = 0; k < 3; k++) for (int h = 0; h < 3; h++) xx[k][h] = xx[k][h] / w - x[k] * x[h] / (w * w);
      double v[3];
      if (!thinnest(xx, v)) continue;
      const double side = v[0] * c.d[0] + v[1] * c.d[1] + v[2] * c.d[2];
      for (int k = 0; k < 3; k++) { s[i].p[k] = c.p[k]; s[i].n[k] = float(side < 0 ? -v[k] : v[k]); }
      ok[i] = 1;
    }
  });
  size_t kept = 0;
  float lo[3], hi[3];
  for (int k = 0; k < 3; k++) { lo[k] = 1e9f; hi[k] = -1e9f; }
  for (size_t i = 0; i < m; i++) if (ok[i]) { for (int k = 0; k < 3; k++) { lo[k] = std::min(lo[k], s[i].p[k]); hi[k] = std::max(hi[k], s[i].p[k]); } s[kept++] = s[i]; }
  s.resize(kept);
  if (kept < 100) return out;
  // the solver's cube is 2^depth cells wide: made so wide that a cell has the same size for every object
  const double size = std::max({hi[0] - lo[0], hi[1] - lo[1], hi[2] - lo[2]});
  PR::SolutionParameters<float> sp;
  sp.depth = 5;
  while ((1u << sp.depth) * o.poisson_cell < size * 1.1) sp.depth++;
  sp.scale = float((1u << sp.depth) * o.poisson_cell / size);
  // the library stays on one thread, its default: see third_party/poisson/README.md
  using Sig = PoissonRecon::IsotropicUIntPack<3, PoissonRecon::FEMDegreeAndBType<PR::DefaultFEMDegree, PR::DefaultFEMBoundary>::Signature>;
  In in(s);
  const std::unique_ptr<PoissonRecon::Reconstructor::Implicit<float, 3, Sig>> f(PR::Solver<float, 3, Sig>::Solve(in, sp));
  Verts vs(out.verts);
  Faces ts(out.tris);
  f->extractLevelSet(vs, ts, PoissonRecon::Reconstructor::LevelSetExtractionParameters());
  // only where there are points: the rest is invented
  const size_t nv = out.verts.size() / 3;
  std::vector<uint8_t> near(nv);
  const int far = int(std::ceil(o.poisson_far / cell));
  parallel_range(o.threads, nv, [&](size_t begin, size_t end) {
    for (size_t i = begin; i < end; i++) {
      const float* q = &out.verts[i * 3];
      const uint64_t key = cell_of(q, cell);
      for (int a = -far; a <= far && !near[i]; a++) for (int b = -far; b <= far && !near[i]; b++) for (int e = -far; e <= far; e++) {
        const uint32_t j = cells.find(key + uint64_t(cell_step(a, b, e)));
        if (j == kNone) continue;
        double l = 0;
        for (int k = 0; k < 3; k++) l += (q[k] - mean[j].p[k]) * (q[k] - mean[j].p[k]);
        if (l <= o.poisson_far * o.poisson_far) { near[i] = 1; break; }
      }
    }
  });
  size_t t = 0;
  for (size_t i = 0; i < out.tris.size(); i += 3) if (near[out.tris[i]] && near[out.tris[i + 1]] && near[out.tris[i + 2]]) for (size_t k = 0; k < 3; k++) out.tris[t++] = out.tris[i + k];
  out.tris.resize(t);
  drop_small_parts(out, o.min_triangles);
  return out;
}
}  // namespace scanner::mesh
