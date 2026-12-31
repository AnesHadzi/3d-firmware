// The distance grids and the surface between them: web/mesh.js (Tsdf, TwoGrids, surfaceNets, nearPoints, dropSmallParts).
// Every point walks its camera ray +-trunc and adds a weighted signed distance (positive toward the camera) to the voxels around
// the ray. The coarse grid is held whole; the fine one, 8 times the voxels, only for the slab a thread works on.
#include <bit>
#include <limits>
#include <memory>
#include "mesh/cells.hpp"
#include "mesh/mesh.hpp"
#include "mesh/vec4.hpp"
namespace scanner::mesh {
namespace {
constexpr int CH = 16, CHV = CH * CH * CH, B = 2 * CH;   // chunk of the grids; block of the joined grid: the fine voxels of one coarse chunk
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
constexpr float kNaNf = std::numeric_limits<float>::quiet_NaN();

struct Chunk { float a[CHV * 4]; };   // per voxel W, W*d, W*d*d, N (the trilinear shares: about the number of points)
class Grid {
 public:
  Chunk* get(int ci, int cj, int ck) {   // chunk indices
    const uint64_t key = cell_key(ci, cj, ck);
    if (key == last_) return chunk_;
    const uint32_t c = index_.add(key);
    if (c == chunks_.size()) chunks_.push_back(std::make_unique<Chunk>());
    last_ = key;
    return chunk_ = chunks_[c].get();
  }
  const Chunk* find(uint64_t key) const { const uint32_t c = index_.find(key); return c == kNone ? nullptr : chunks_[c].get(); }
  const std::vector<uint64_t>& keys() const { return index_.keys(); }
  std::vector<std::unique_ptr<Chunk>> take() { return std::move(chunks_); }
  void put(uint64_t key, std::unique_ptr<Chunk> c) { index_.add(key); chunks_.push_back(std::move(c)); }
 private:
  KeyIndex index_;
  std::vector<std::unique_ptr<Chunk>> chunks_;
  uint64_t last_ = kNoKey;
  Chunk* chunk_ = nullptr;
};

struct Rays {   // per point: where it is, the direction to the camera, the weight; 0 = not used
  const std::vector<float>& pos;
  std::vector<float> mid;    // per frame: the middle of the two cameras
  const std::vector<uint32_t>& frame;
  std::vector<float> w;
};

// Voxel (i, j, k) is stored at (i, j, k) - shift. Only voxels stored at lo <= x < hi along the axis are written.
void integrate(Grid& g, const Rays& r, const std::vector<std::vector<uint32_t>>& lists, double voxel, double band, int shift, int axis, int lo, int hi) {
  const int m = int(std::floor(band / voxel + 1e-9));
  const float v = float(voxel), trunc = float(band), per = float(1 / voxel);
  for (const auto& list : lists) for (const uint32_t p : list) {
    const float wt = r.w[p];
    const F4 P = load3(&r.pos[size_t(p) * 3]), to = load3(&r.mid[size_t(r.frame[p]) * 3]) - P;
    const float len = std::sqrt(dot3(to, to));
    if (!(len > 0) || !std::isfinite(len)) continue;
    const F4 U = to / len, start = P * per - 0.5f;
    for (int s = -m; s <= m; s++) {
      const F4 G = start + U * float(s);
      const float bx = std::floor(G[0]), by = std::floor(G[1]), bz = std::floor(G[2]);
      const int b[3] = {int(bx) - shift, int(by) - shift, int(bz) - shift};
      if (b[axis] + 1 < lo || b[axis] >= hi) continue;
      const F4 base{bx, by, bz, 0}, f = G - base;
      // the 8 voxels as two layers of four (x, y): their shares of the point and their distances along the ray
      const F4 sx{1 - f[0], f[0], 1 - f[0], f[0]}, sy{1 - f[1], 1 - f[1], f[1], f[1]}, share = sx * sy;
      const float d0 = dot3((base + 0.5f) * v - P, U), ux = U[0] * v, uy = U[1] * v, uz = U[2] * v;
      const F4 tri[2] = {share * (1 - f[2]), share * f[2]}, near = F4{d0, d0 + ux, d0 + uy, d0 + ux + uy}, dist[2] = {near, near + uz};
      const bool one = (b[0] & 15) != 15 && (b[1] & 15) != 15 && (b[2] & 15) != 15;   // all 8 voxels in one chunk
      Chunk* c = one ? g.get(b[0] >> 4, b[1] >> 4, b[2] >> 4) : nullptr;
      if (one && std::max(std::abs(d0), std::abs(d0 + ux + uy + uz)) + std::abs(ux) + std::abs(uy) + std::abs(uz) <= trunc) {   // and all inside the band: nothing to check
        float* row = c->a + (((b[2] & 15) * CH + (b[1] & 15)) * CH + (b[0] & 15)) * 4;
        for (int z = 0; z < 2; z++, row += CH * CH * 4) {
          const F4 t = tri[z], W = t * wt, D = W * dist[z], E = D * dist[z];
          store4(row, load4(row) + F4{W[0], D[0], E[0], t[0]});
          store4(row + 4, load4(row + 4) + F4{W[1], D[1], E[1], t[1]});
          store4(row + CH * 4, load4(row + CH * 4) + F4{W[2], D[2], E[2], t[2]});
          store4(row + CH * 4 + 4, load4(row + CH * 4 + 4) + F4{W[3], D[3], E[3], t[3]});
        }
        continue;
      }
      for (int q = 0; q < 8; q++) {
        const int at[3] = {b[0] + (q & 1), b[1] + ((q >> 1) & 1), b[2] + (q >> 2)};
        if (at[axis] < lo || at[axis] >= hi) continue;
        const float t = tri[q >> 2][q & 3], d = dist[q >> 2][q & 3];
        if (!(t > 0) || d > trunc || d < -trunc) continue;
        if (!one) c = g.get(at[0] >> 4, at[1] >> 4, at[2] >> 4);
        float* a = c->a + (((at[2] & 15) * CH + (at[1] & 15)) * CH + (at[0] & 15)) * 4;
        const float W = t * wt, D = W * d;
        store4(a, load4(a) + F4{W, D, D * d, t});
      }
    }
  }
}

// The joined grid: the fine distance where there are points enough for it, the coarse one where the laser lines lie further apart
// than the fine voxels, a mix in between; NaN = no surface near. Block (i, j, k) holds the fine voxels 32 i + 1 ... 32 i + 32.
struct Block { float d[B * B * B]; };
class Joiner {
 public:
  Joiner(const Grid& coarse, const Options& o) : g_(coarse), o_(o), q_(size_t(N * N * N)), torn_(q_.size()) {}
  std::unique_ptr<Block> join(uint64_t key, const Grid& fine) {
    read(key);
    std::unique_ptr<Block> out;
    bool have_whole = false;
    const Chunk* f[8];
    // fine chunks are half as wide: this chunk's 8 have the doubled indices
    const int64_t ci = int64_t(key >> 42) - (1 << 20), cj = int64_t((key >> 21) & 0x1FFFFF) - (1 << 20), ck = int64_t(key & 0x1FFFFF) - (1 << 20);
    for (int c = 0; c < 8; c++) f[c] = fine.find(cell_key(ci * 2 + (c & 1), cj * 2 + ((c >> 1) & 1), ck * 2 + (c >> 2)));
    const double near = o_.voxel * 1.8;   // only around the surface
    for (int k = 0; k < CH; k++) for (int j = 0; j < CH; j++) for (int i = 0; i < CH; i++) {
      double q[8];
      bool close = false, clash = false, gap = false;
      for (int c = 0; c < 8; c++) {
        const size_t a = at(i + (c & 1), j + ((c >> 1) & 1), k + (c >> 2));
        q[c] = q_[a];
        if (std::abs(q[c]) < near) close = true;
        else if (std::isnan(q[c])) { gap = true; clash |= torn_[a]; }
      }
      if (!close) continue;
      if (gap) {
        // a cell with unknown corners closes a gap between lines only if many of the 125 cells around it are whole
        if (!have_whole) { find_whole(); have_whole = true; }
        int m = 0;
        for (int c = -2; c <= 2; c++) for (int b = -2; b <= 2; b++) for (int a = -2; a <= 2; a++) m += whole_[at(i + a, j + b, k + c)];
        if (m < 15) continue;
      }
      if (!out) { out = std::make_unique_for_overwrite<Block>(); std::fill(out->d, out->d + B * B * B, kNaNf); }
      for (int c = 0; c < 8; c++) {   // the 8 fine centers between these 8 coarse ones: a quarter and three quarters of the way
        double sum = 0, part = 0;     // a corner nobody saw is left out, as long as most of the weight is there
        for (int p = 0; p < 8; p++) {
          if (std::isnan(q[p])) continue;
          const int x = c ^ p;
          const double t = (x & 1 ? 0.25 : 0.75) * (x & 2 ? 0.25 : 0.75) * (x & 4 ? 0.25 : 0.75);
          sum += t * q[p]; part += t;
        }
        double d = !clash && part >= 0.5 ? sum / part : kNaN;
        const int x = 2 * i + (c & 1), y = 2 * j + ((c >> 1) & 1), z = 2 * k + (c >> 2);
        if (const Chunk* h = f[(x >> 4) | (y >> 4) << 1 | (z >> 4) << 2]) {
          const float* a = h->a + (((z & 15) * CH + (y & 15)) * CH + (x & 15)) * 4;
          const double W = a[0];
          if (W > 0) {
            const double D = a[1] / W;
            if (!(std::sqrt(std::max(a[2] / W - D * D, 0.0)) > o_.max_std)) d = (a[3] * D + o_.trust * d) / (a[3] + o_.trust);
          }
        }
        out->d[(z * B + y) * B + x] = float(d);
      }
    }
    return out;
  }
 private:
  static constexpr int N = CH + 5;   // the coarse distances from 2 voxels before the chunk to 2 after the corners of its last cell
  static size_t at(int i, int j, int k) { return size_t(((k + 2) * N + j + 2) * N + i + 2); }
  void read(uint64_t key) {
    const Chunk* c[27];
    for (int a = 0; a < 27; a++) c[a] = g_.find(key + uint64_t(cell_step(a % 3 - 1, a / 3 % 3 - 1, a / 9 - 1)));
    for (int k = -2; k < CH + 3; k++) for (int j = -2; j < CH + 3; j++) for (int i = -2; i < CH + 3; i++) {
      double d = kNaN;
      bool torn = false;
      if (const Chunk* h = c[((i >> 4) + 1) + ((j >> 4) + 1) * 3 + ((k >> 4) + 1) * 9]) {
        const float* a = h->a + (((k & 15) * CH + (j & 15)) * CH + (i & 15)) * 4;
        const double W = a[0];
        if (W > 0) {
          const double D = a[1] / W;
          torn = std::sqrt(std::max(a[2] / W - D * D, 0.0)) > o_.max_std;
          if (!torn && !(a[3] < o_.min_hits)) d = D;
        }
      }
      q_[at(i, j, k)] = d; torn_[at(i, j, k)] = torn;
    }
  }
  void find_whole() {   // cells at the surface with all their 8 corners known
    whole_.assign(q_.size(), 0);
    for (int k = -2; k < CH + 2; k++) for (int j = -2; j < CH + 2; j++) for (int i = -2; i < CH + 2; i++) {
      bool known = true, surface = false;
      for (int c = 0; c < 8 && known; c++) { const double d = q_[at(i + (c & 1), j + ((c >> 1) & 1), k + (c >> 2))]; known = !std::isnan(d); surface |= std::abs(d) < o_.voxel; }
      whole_[at(i, j, k)] = known && surface;
    }
  }
  const Grid& g_;
  const Options& o_;
  std::vector<double> q_;
  std::vector<uint8_t> torn_, whole_;
};

struct Joined {
  KeyIndex index;
  std::vector<std::unique_ptr<Block>> blocks;
  const Block* find(uint64_t key) const { const uint32_t c = index.find(key); return c == kNone ? nullptr : blocks[c].get(); }
};

// Which cells of a block have a vertex, and its number among them.
struct Marks {
  uint64_t bits[B * B * B / 64] = {};
  uint32_t before[B * B * B / 64] = {}, first = 0;
  void set(int c) { bits[c >> 6] |= uint64_t(1) << (c & 63); }
  uint32_t find(int c) const { const uint64_t b = bits[c >> 6], one = uint64_t(1) << (c & 63); return b & one ? first + before[c >> 6] + uint32_t(std::popcount(b & (one - 1))) : kNone; }
};

Mesh nets(const Joined& g, double v, int threads) {   // v: the fine voxel
  const size_t nb = g.blocks.size();
  std::vector<std::unique_ptr<Marks>> marks(nb);
  std::vector<std::vector<float>> verts(nb);
  std::vector<std::vector<uint32_t>> tris(nb);
  constexpr int L = B + 1;
  // the distances of a block and the first layer of the ones after it
  const auto load = [&](size_t b, std::vector<float>& D) {
    D.resize(size_t(L * L * L));
    const Block* q[8];
    for (int c = 0; c < 8; c++) q[c] = g.find(g.index.keys()[b] + uint64_t(cell_step(c & 1, (c >> 1) & 1, c >> 2)));
    for (int k = 0; k < L; k++) for (int j = 0; j < L; j++) {
      const int c = (j >> 5) << 1 | (k >> 5) << 2, o = ((k & 31) * B + (j & 31)) * B;
      float* to = &D[size_t((k * L + j) * L)];
      if (q[c]) std::copy(q[c]->d + o, q[c]->d + o + B, to); else std::fill(to, to + B, kNaNf);
      to[B] = q[c | 1] ? q[c | 1]->d[o] : kNaNf;
    }
  };
  // vertices: a cell is the 8 voxels from (i, j, k) up; it needs all 8 and a sign change
  parallel_jobs(threads, nb, [&](size_t b) {
    thread_local std::vector<float> D;
    load(b, D);
    const uint64_t key = g.index.keys()[b];
    const double o0 = double((int64_t(key >> 42) - (1 << 20)) * B + 1), o1 = double((int64_t((key >> 21) & 0x1FFFFF) - (1 << 20)) * B + 1), o2 = double((int64_t(key & 0x1FFFFF) - (1 << 20)) * B + 1);
    static constexpr int edges[12][2] = {{0, 1}, {2, 3}, {4, 5}, {6, 7}, {0, 2}, {1, 3}, {4, 6}, {5, 7}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
    auto mark = std::make_unique<Marks>();
    for (int k = 0; k < B; k++) for (int j = 0; j < B; j++) for (int i = 0; i < B; i++) {
      const float* p = &D[size_t((k * L + j) * L + i)];
      if (std::isnan(p[0])) continue;
      const float d[8] = {p[0], p[1], p[L], p[L + 1], p[L * L], p[L * L + 1], p[L * L + L], p[L * L + L + 1]};
      int pos = 0, neg = 0;
      for (const float x : d) { pos += x > 0; neg += x <= 0; }   // NaN is neither
      if (pos + neg != 8 || !pos || !neg) continue;
      double sx = 0, sy = 0, sz = 0;
      int n = 0;
      for (const auto& [a, c] : edges) {
        if ((d[a] > 0) == (d[c] > 0)) continue;
        const double t = double(d[a]) / (double(d[a]) - double(d[c]));
        sx += (a & 1) + t * ((c & 1) - (a & 1)); sy += ((a >> 1) & 1) + t * (((c >> 1) & 1) - ((a >> 1) & 1)); sz += (a >> 2) + t * ((c >> 2) - (a >> 2));
        n++;
      }
      mark->set((k * B + j) * B + i);
      verts[b].insert(verts[b].end(), {float((o0 + i + 0.5 + sx / n) * v), float((o1 + j + 0.5 + sy / n) * v), float((o2 + k + 0.5 + sz / n) * v)});
    }
    uint32_t sum = 0;
    for (size_t w = 0; w < std::size(mark->bits); w++) { mark->before[w] = sum; sum += uint32_t(std::popcount(mark->bits[w])); }
    marks[b] = std::move(mark);
  });
  std::vector<size_t> first(nb + 1);
  for (size_t b = 0; b < nb; b++) { marks[b]->first = uint32_t(first[b]); first[b + 1] = first[b] + verts[b].size() / 3; }
  // faces: one quad across every voxel edge whose ends differ in sign, when the four cells around it have a vertex
  parallel_jobs(threads, nb, [&](size_t b) {
    thread_local std::vector<float> D;
    load(b, D);
    const Marks* m[8];   // this block and the ones before it
    for (int c = 0; c < 8; c++) { const uint32_t q = g.index.find(g.index.keys()[b] - uint64_t(cell_step(c & 1, (c >> 1) & 1, c >> 2))); m[c] = q == kNone ? nullptr : marks[q].get(); }
    const auto vertex = [&](const int* s) { const Marks* q = m[(s[0] < 0) | (s[1] < 0) << 1 | (s[2] < 0) << 2]; return q ? q->find(((s[2] & 31) * B + (s[1] & 31)) * B + (s[0] & 31)) : kNone; };
    static constexpr int around[4][2] = {{-1, -1}, {0, -1}, {0, 0}, {-1, 0}}, step[3] = {1, L, L * L};
    for (int k = 0; k < B; k++) for (int j = 0; j < B; j++) for (int i = 0; i < B; i++) {
      const float* p = &D[size_t((k * L + j) * L + i)];
      if (std::isnan(p[0])) continue;
      for (int a = 0; a < 3; a++) {
        const float d1 = p[step[a]];
        if (std::isnan(d1) || (p[0] > 0) == (d1 > 0)) continue;
        const int e = (a + 1) % 3, f = (a + 2) % 3;   // the other two axes, so that a = e x f
        uint32_t q[4];
        bool all = true;
        for (int c = 0; c < 4 && all; c++) { int s[3] = {i, j, k}; s[e] += around[c][0]; s[f] += around[c][1]; q[c] = vertex(s); all = q[c] != kNone; }
        if (!all) continue;
        if (p[0] > 0) { std::swap(q[0], q[3]); std::swap(q[1], q[2]); }   // the positive side (toward the camera) is the outside
        tris[b].insert(tris[b].end(), {q[0], q[1], q[2], q[0], q[2], q[3]});
      }
    }
  });
  Mesh out;
  out.verts.reserve(first[nb] * 3);
  size_t nt = 0;
  for (const auto& t : tris) nt += t.size();
  out.tris.reserve(nt);
  for (size_t b = 0; b < nb; b++) { out.verts.insert(out.verts.end(), verts[b].begin(), verts[b].end()); verts[b] = {}; out.tris.insert(out.tris.end(), tris[b].begin(), tris[b].end()); tris[b] = {}; }
  return out;
}

// Leaves out the triangles that have a corner with no point in its cube of `size` mm or one next to it: the coarse grid reaches past
// the last points, over holes and borders.
void near_points(Mesh& m, const Rays& r, double size, int threads) {
  const Cells cells(r.w.size(), threads, [&](size_t i) { return r.w[i] != 0 ? cell_of(&r.pos[i * 3], size) : kNoKey; });
  std::vector<uint8_t> ok(m.verts.size() / 3);
  parallel_range(threads, ok.size(), [&](size_t a, size_t b) {
    for (size_t i = a; i < b; i++) {
      const uint64_t key = cell_of(&m.verts[i * 3], size);
      bool near = cells.find(key) != kNone;
      for (int x = -1; x <= 1 && !near; x++) for (int y = -1; y <= 1 && !near; y++) for (int z = -1; z <= 1 && !near; z++) near = cells.find(key + uint64_t(cell_step(x, y, z))) != kNone;
      ok[i] = near;
    }
  });
  size_t n = 0;
  for (size_t t = 0; t < m.tris.size(); t += 3) if (ok[m.tris[t]] && ok[m.tris[t + 1]] && ok[m.tris[t + 2]]) { for (size_t k = 0; k < 3; k++) m.tris[n + k] = m.tris[t + k]; n += 3; }
  m.tris.resize(n);
}

}  // namespace

// Parts with fewer triangles are dropped (stray bits), and unused vertices removed.
void drop_small_parts(Mesh& m, uint32_t least) {
  std::vector<uint32_t> parent(m.verts.size() / 3), count(parent.size()), to(parent.size(), kNone);
  for (uint32_t i = 0; i < parent.size(); i++) parent[i] = i;
  const auto find = [&](uint32_t x) { while (parent[x] != x) x = parent[x] = parent[parent[x]]; return x; };
  for (size_t t = 0; t < m.tris.size(); t += 3) { const uint32_t a = find(m.tris[t]); parent[find(m.tris[t + 1])] = a; parent[find(m.tris[t + 2])] = a; }
  for (size_t t = 0; t < m.tris.size(); t += 3) count[find(m.tris[t])]++;
  std::vector<float> verts;
  verts.reserve(m.verts.size());
  size_t n = 0;
  for (size_t t = 0; t < m.tris.size(); t += 3) {
    if (count[find(m.tris[t])] < least) continue;
    for (size_t k = 0; k < 3; k++) {
      const uint32_t v = m.tris[t + k];
      if (to[v] == kNone) { to[v] = uint32_t(verts.size() / 3); verts.insert(verts.end(), &m.verts[size_t(v) * 3], &m.verts[size_t(v) * 3] + 3); }
      m.tris[n++] = to[v];
    }
  }
  m.tris.resize(n);
  m.verts = std::move(verts);
}

Mesh surface(const Points& p, const std::vector<float>& cams, const Options& o) {
  const size_t n = p.size();
  const int threads = std::max(o.threads, 1);
  Rays r{p.pos, std::vector<float>(cams.size() / 2), p.frame, std::vector<float>(n)};
  for (size_t f = 0; f < cams.size() / 6; f++) for (size_t k = 0; k < 3; k++) r.mid[f * 3 + k] = float((double(cams[f * 6 + k]) + cams[f * 6 + 3 + k]) / 2);
  float low[3] = {1e30f, 1e30f, 1e30f}, high[3] = {-1e30f, -1e30f, -1e30f};
  for (size_t i = 0; i < n; i++) {
    if (p.src[i] != 2 || !(p.w[i] > 0) || size_t(p.frame[i]) * 6 + 5 >= cams.size() || !std::isfinite(cams[size_t(p.frame[i]) * 6])) continue;
    r.w[i] = std::sqrt(p.w[i]);   // the weights in the cloud differ up to 2500 times, how far the points scatter hardly: the root makes a better surface
    for (size_t k = 0; k < 3; k++) { low[k] = std::min(low[k], p.pos[i * 3 + k]); high[k] = std::max(high[k], p.pos[i * 3 + k]); }
  }
  if (low[0] > high[0]) return {};

  // slabs of whole coarse chunks along the longest side, with about the same number of points; each is one thread's work
  int axis = 0;
  for (int k = 1; k < 3; k++) if (high[k] - low[k] > high[axis] - low[axis]) axis = k;
  const double wide = o.voxel * CH, reach = o.trunc + 2 * o.voxel;
  const int c0 = cell_at(low[axis] - reach, wide), c1 = cell_at(high[axis] + reach, wide) + 1;
  std::vector<size_t> per(size_t(c1 - c0));
  for (size_t i = 0; i < n; i++) if (r.w[i] > 0) per[size_t(cell_at(p.pos[i * 3 + size_t(axis)], wide) - c0)]++;
  size_t total = 0, sum = 0;
  for (const size_t c : per) total += c;
  const size_t want = threads == 1 ? 8 : size_t(threads) * 4;
  std::vector<int> cut{c0};
  for (int c = c0; c < c1; c++) { sum += per[size_t(c - c0)]; if (sum * want >= total * cut.size() && c + 1 < c1) cut.push_back(c + 1); }
  cut.push_back(c1);
  const size_t slabs = cut.size() - 1;
  // the points that reach into each slab, in their order: the sums do not depend on the number of threads
  const size_t ranges = size_t(threads) * 4;
  std::vector<std::vector<std::vector<uint32_t>>> lists(slabs, std::vector<std::vector<uint32_t>>(ranges));
  parallel_jobs(threads, ranges, [&](size_t q) {
    for (size_t i = n * q / ranges; i < n * (q + 1) / ranges; i++) {
      if (!(r.w[i] > 0)) continue;
      const double x = p.pos[i * 3 + size_t(axis)];
      size_t s = size_t(std::upper_bound(cut.begin(), cut.end(), cell_at(x - reach, wide)) - cut.begin());
      s = s ? s - 1 : 0;
      for (const int last = cell_at(x + reach, wide); s < slabs && cut[s] <= last; s++) lists[s][q].push_back(uint32_t(i));
    }
  });

  Joined joined;
  {
    std::vector<Grid> part(slabs);
    parallel_jobs(threads, slabs, [&](size_t s) { integrate(part[s], r, lists[s], o.voxel, o.trunc, 0, axis, cut[s] * CH, cut[s + 1] * CH); });
    Grid coarse;
    std::vector<size_t> first{0};
    for (auto& g : part) { const auto keys = g.keys(); auto chunks = g.take(); for (size_t c = 0; c < keys.size(); c++) coarse.put(keys[c], std::move(chunks[c])); first.push_back(first.back() + keys.size()); }
    part.clear();
    std::vector<std::unique_ptr<Block>> blocks(coarse.keys().size());
    parallel_jobs(threads, slabs, [&](size_t s) {
      Grid fine;
      integrate(fine, r, lists[s], o.voxel / 2, o.fine, 1, axis, cut[s] * B, cut[s + 1] * B);
      lists[s] = {};
      Joiner j(coarse, o);
      for (size_t c = first[s]; c < first[s + 1]; c++) blocks[c] = j.join(coarse.keys()[c], fine);
    });
    // in the order of their places: the slabs, and with them the order of the chunks, depend on the number of threads
    std::vector<uint32_t> order;
    for (uint32_t c = 0; c < blocks.size(); c++) if (blocks[c]) order.push_back(c);
    std::sort(order.begin(), order.end(), [&](uint32_t a, uint32_t b) { return coarse.keys()[a] < coarse.keys()[b]; });
    for (const uint32_t c : order) { joined.index.add(coarse.keys()[c]); joined.blocks.push_back(std::move(blocks[c])); }
  }
  Mesh m = nets(joined, o.voxel / 2, threads);
  joined = {};
  near_points(m, r, o.voxel, threads);
  drop_small_parts(m, o.min_triangles);
  return m;
}
}  // namespace scanner::mesh
