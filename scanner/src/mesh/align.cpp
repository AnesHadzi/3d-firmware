// The stations of a scan fitted to each other by the shape of the object (point-to-plane ICP), each held weakly where the dots put it.
// The method and the numbers of web/align.js (icpStations with dots): change both.
#include <algorithm>
#include <cmath>
#include "mesh/cells.hpp"
#include "mesh/mesh.hpp"
namespace scanner::mesh {
namespace {
constexpr double kHoldTurn = 0.000003, kHoldShift = 0.002;   // the pull back, against the data's: see web/align.js
constexpr struct { double voxel, dist; } kLevels[] = {{1.5, 4}, {1, 2}, {0.5, 1}};   // mm, coarse to fine
constexpr int kIterations = 10;
constexpr double kSamples = 1000;       // points of a station that look for a partner in one iteration
constexpr double kSameTilt = 3;         // degrees: more starts a new turn of the disc
constexpr float kDiscZ = 2, kDiscR = 90;   // the disc is round: it says nothing about the turn
using Floats = std::vector<float>;

// The points of every cube of side `cell`, in the order of the points.
class Grid {
 public:
  Grid(const Floats& p, double cell) : cell_(cell), of_(p.size() / 3) {
    for (size_t i = 0; i < of_.size(); i++) of_[i] = index_.add(cell_of(&p[i * 3], cell));
    start_.assign(index_.size() + 1, 0);
    for (const uint32_t c : of_) start_[c + 1]++;
    for (size_t c = 0; c < index_.size(); c++) start_[c + 1] += start_[c];
    std::vector<uint32_t> at(start_.begin(), start_.end() - 1);
    item_.resize(of_.size());
    for (uint32_t i = 0; i < of_.size(); i++) item_[at[of_[i]]++] = i;
  }
  size_t size() const { return index_.size(); }
  const uint32_t* begin(size_t c) const { return item_.data() + start_[c]; }
  const uint32_t* end(size_t c) const { return item_.data() + start_[c + 1]; }
  template <class F> void around(const float* p, const F& f) const {   // f(point) for the 27 cubes around p
    const uint64_t key = cell_of(p, cell_);
    for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int c = -1; c <= 1; c++)
      if (const uint32_t k = index_.find(key + uint64_t(cell_step(a, b, c))); k != kNone) for (const uint32_t* i = begin(k); i < end(k); i++) f(*i);
  }
 private:
  double cell_;
  KeyIndex index_;
  std::vector<uint32_t> of_, start_, item_;
};

Floats thin(const Floats& p, double voxel) {   // the average point of every cube
  const Grid g(p, voxel);
  Floats out;
  out.reserve(g.size() * 3);
  for (size_t c = 0; c < g.size(); c++) {
    double s[3] = {};
    for (const uint32_t* i = g.begin(c); i < g.end(c); i++) for (size_t a = 0; a < 3; a++) s[a] += double(p[*i * 3 + a]);
    for (const double v : s) out.push_back(float(v / double(g.end(c) - g.begin(c))));
  }
  return out;
}

V3 smallest(M3 a) {   // direction of least spread of a symmetric matrix (Jacobi rotations)
  M3 v{1, 0, 0, 0, 1, 0, 0, 0, 1};
  constexpr size_t pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
  for (int sweep = 0; sweep < 8; sweep++) for (const auto& [p, q] : pairs) {
    const double apq = a[p * 3 + q];
    if (std::abs(apq) < 1e-15) continue;
    const double th = (a[q * 3 + q] - a[p * 3 + p]) / (2 * apq), t = (th < 0 ? -1 : 1) / (std::abs(th) + std::hypot(th, 1)), c = 1 / std::hypot(t, 1), s = t * c;
    const auto turn = [&](double& x, double& y) { const double u = x; x = c * u - s * y; y = s * u + c * y; };
    for (size_t k = 0; k < 3; k++) turn(a[k * 3 + p], a[k * 3 + q]);
    for (size_t k = 0; k < 3; k++) turn(a[p * 3 + k], a[q * 3 + k]);
    for (size_t k = 0; k < 3; k++) turn(v[k * 3 + p], v[k * 3 + q]);
  }
  const size_t m = a[0] <= a[4] ? (a[0] <= a[8] ? 0 : 2) : (a[4] <= a[8] ? 1 : 2);
  return {v[m], v[3 + m], v[6 + m]};
}

Floats normals(const Floats& p, double radius, const V3& cam) {   // toward the camera; 0 0 0 with too few neighbors
  const Grid g(p, radius);
  Floats out(p.size(), 0.f);
  for (size_t i = 0; i < p.size(); i += 3) {
    double n = 0, s[3] = {}, m[6] = {};
    g.around(&p[i], [&](uint32_t j) {
      const double x = double(p[j * 3]) - double(p[i]), y = double(p[j * 3 + 1]) - double(p[i + 1]), z = double(p[j * 3 + 2]) - double(p[i + 2]);
      if (x * x + y * y + z * z > radius * radius) return;
      n++; s[0] += x; s[1] += y; s[2] += z;
      m[0] += x * x; m[1] += x * y; m[2] += x * z; m[3] += y * y; m[4] += y * z; m[5] += z * z;
    });
    if (n < 6) continue;
    m[0] -= s[0] * s[0] / n; m[1] -= s[0] * s[1] / n; m[2] -= s[0] * s[2] / n; m[3] -= s[1] * s[1] / n; m[4] -= s[1] * s[2] / n; m[5] -= s[2] * s[2] / n;
    const V3 v = smallest({m[0], m[1], m[2], m[1], m[3], m[4], m[2], m[4], m[5]});
    const double to = v[0] * (cam[0] - double(p[i])) + v[1] * (cam[1] - double(p[i + 1])) + v[2] * (cam[2] - double(p[i + 2]));
    for (size_t a = 0; a < 3; a++) out[i + a] = float(to < 0 ? -v[a] : v[a]);
  }
  return out;
}

std::vector<double> solve(std::vector<double> A, std::vector<double> b) {   // Gaussian elimination; A is symmetric positive definite
  const size_t n = b.size();
  for (size_t c = 0; c < n; c++) for (size_t r = c + 1; r < n; r++) {
    const double f = A[r * n + c] / A[c * n + c];
    if (f == 0) continue;
    for (size_t k = c; k < n; k++) A[r * n + k] -= f * A[c * n + k];
    b[r] -= f * b[c];
  }
  for (size_t r = n; r-- > 0;) {
    for (size_t k = r + 1; k < n; k++) b[r] -= A[r * n + k] * b[k];
    b[r] /= A[r * n + r];
  }
  return b;
}

// How a point's distance to a surface with normal n changes with a small turn (about the middle, at distance L) and move.
std::array<double, 6> pull(const float* p, const float* n, const V3& mid, double L) {
  const double x = double(p[0]) - mid[0], y = double(p[1]) - mid[1], z = double(p[2]) - mid[2], a = double(n[0]), b = double(n[1]), c = double(n[2]);
  return {(y * c - z * b) / L, (z * a - x * c) / L, (x * b - y * a) / L, a, b, c};
}

// Fitting the stations to each other says nothing about where all of them are together: they can tip or drift as one, and the disc cut
// would then be crooked. So the first turn stays, on average, where the dots put it.
void anchor(std::vector<Move>& T, const std::vector<Station>& s, const V3& mid) {
  size_t n = 1;
  while (n < T.size() && std::hypot(s[n].tilt_x - s[0].tilt_x, s[n].tilt_y - s[0].tilt_y) <= kSameTilt) n++;
  V3 w{}, to{};
  for (size_t k = 0; k < n; k++) {
    const V3 r = rot_log(mul(transposed(T[0].R), T[k].R)), q = move_point(T[k], mid);
    for (size_t a = 0; a < 3; a++) { w[a] += r[a] / double(n); to[a] += q[a] / double(n); }
  }
  const M3 back = transposed(mul(T[0].R, rot_exp(w[0], w[1], w[2])));
  for (Move& m : T) {   // x -> back (x - to) + mid
    m.t = mul(back, V3{m.t[0] - to[0], m.t[1] - to[1], m.t[2] - to[2]});
    for (size_t a = 0; a < 3; a++) m.t[a] += mid[a];
    m.R = mul(back, m.R);
  }
}

double grip(const std::vector<Floats>& pts, const std::vector<Floats>& nrm, const V3& mid, double L) {
  std::vector<double> H(36), x{1, 0.9, 1.1, 0.8, 1.2, 1};
  double n = 0;
  for (size_t k = 0; k < pts.size(); k++) for (size_t i = 0; i < pts[k].size(); i += 3) {
    if (nrm[k][i] == 0 && nrm[k][i + 1] == 0 && nrm[k][i + 2] == 0) continue;
    const auto J = pull(&pts[k][i], &nrm[k][i], mid, L);
    for (size_t a = 0; a < 6; a++) for (size_t b = 0; b < 6; b++) H[a * 6 + b] += J[a] * J[b];
    n++;
  }
  if (n < 6) return 0;
  for (double& h : H) h /= n;
  for (size_t a = 0; a < 6; a++) H[a * 7] += 1e-9;
  double len = 1;
  for (int it = 0; it < 50; it++) {   // inverse iteration: 1 / len is the smallest eigenvalue
    x = solve(H, x);
    len = 0;
    for (const double v : x) len += v * v;
    len = std::sqrt(len);
    for (double& v : x) v /= len;
  }
  return std::sqrt(1 / len);
}
}  // namespace

Alignment align_stations(const Points& p, const Poses& poses, int threads) {
  const size_t n = poses.stations.size(), frames = poses.cams.size() / 6;
  Alignment out;
  out.moves.resize(n);
  if (n < 2) return out;
  // per station: the object's points and the middle of its cameras
  std::vector<uint32_t> station(frames, kNone);
  std::vector<V3> cam(n, V3{});
  std::vector<Floats> seen(n);
  for (uint32_t k = 0; k < n; k++) {
    const Station& s = poses.stations[k];
    double count = 0;
    for (size_t f = s.first_frame; f < std::min<size_t>(frames, size_t(s.first_frame) + s.frames); f++) {
      station[f] = k;
      const float* c = &poses.cams[f * 6];
      if (!std::isfinite(c[0])) continue;
      for (size_t a = 0; a < 3; a++) cam[k][a] += (double(c[a]) + double(c[a + 3])) / 2;
      count++;
    }
    for (double& c : cam[k]) c /= std::max(count, 1.0);
  }
  for (size_t i = 0; i < p.size(); i++) {
    const uint32_t k = p.frame[i] < frames ? station[p.frame[i]] : kNone;
    const float* q = &p.pos[i * 3];
    if (k != kNone && q[2] > kDiscZ && q[0] * q[0] + q[1] * q[1] < kDiscR * kDiscR) seen[k].insert(seen[k].end(), q, q + 3);
  }
  // the middle of the object and its size: turns are taken about it, and weighed like moves at that distance
  V3 mid{};
  double count = 0, size = 0;
  for (const Floats& s : seen) for (size_t i = 0; i < s.size(); i += 30) { for (size_t a = 0; a < 3; a++) { const double v = double(s[i + a]); mid[a] += v; size += v * v; } count++; }
  if (count == 0) return out;
  for (double& m : mid) m /= count;
  const double L = std::max(5.0, std::sqrt(std::max(0.0, size / count - (mid[0] * mid[0] + mid[1] * mid[1] + mid[2] * mid[2]))));

  std::vector<Move>& T = out.moves;
  std::vector<Floats> pts(n), nrm(n);
  for (const auto& [voxel, dist] : kLevels) {
    parallel_jobs(threads, n, [&](size_t k) { pts[k] = thin(seen[k], voxel); nrm[k] = normals(pts[k], voxel * 3, cam[k]); });
    if (&voxel == &kLevels[0].voxel) out.grip = grip(pts, nrm, mid, L);
    std::vector<size_t> first(n + 1);
    for (size_t k = 0; k < n; k++) first[k + 1] = first[k] + pts[k].size() / 3;
    Floats all(first[n] * 3), dir(first[n] * 3);   // every station's thinned points where its move puts them now
    std::vector<uint32_t> of(first[n]);
    for (int it = 0; it < kIterations; it++) {
      parallel_jobs(threads, n, [&](size_t k) {
        for (size_t i = 0, o = first[k]; o < first[k + 1]; i += 3, o++) {
          const V3 q = move_point(T[k], {double(pts[k][i]), double(pts[k][i + 1]), double(pts[k][i + 2])}), d = mul(T[k].R, V3{double(nrm[k][i]), double(nrm[k][i + 1]), double(nrm[k][i + 2])});
          for (size_t a = 0; a < 3; a++) { all[o * 3 + a] = float(q[a]); dir[o * 3 + a] = float(d[a]); }
          of[o] = uint32_t(k);
        }
      });
      const Grid g(all, dist);
      // station k with each partner h: 12 x 12 and 12 sums and the weight. Added up in the order of the stations: the result does not depend on the thread count.
      struct Pair { std::array<double, 144> A{}; std::array<double, 12> b{}; double used = 0; };
      std::vector<std::vector<Pair>> found(n);
      parallel_jobs(threads, n, [&](size_t k) {
        found[k].resize(n);
        const double points = double(first[k + 1] - first[k]), stride = std::max(1.0, points / kSamples), cut = dist / 1.5;
        for (double s = 0; s < points; s += stride) {
          const size_t i = first[k] + size_t(s);
          const float *x = &all[i * 3], *d = &dir[i * 3];
          if (d[0] == 0 && d[1] == 0 && d[2] == 0) continue;
          uint32_t best = kNone;
          double d2 = dist * dist;
          g.around(x, [&](uint32_t j) {
            if (of[j] == k) return;
            const float *y = &all[j * 3], *e = &dir[j * 3];
            const double u = double(y[0]) - double(x[0]), v = double(y[1]) - double(x[1]), w = double(y[2]) - double(x[2]), near = u * u + v * v + w * w;
            if (near < d2 && double(d[0]) * double(e[0]) + double(d[1]) * double(e[1]) + double(d[2]) * double(e[2]) > 0.8) { d2 = near; best = j; }   // the same side of the surface
          });
          if (best == kNone) continue;
          const float *y = &all[best * 3], *e = &dir[best * 3];
          const double r = double(e[0]) * (double(x[0]) - double(y[0])) + double(e[1]) * (double(x[1]) - double(y[1])) + double(e[2]) * (double(x[2]) - double(y[2]));
          if (std::abs(r) >= cut) continue;
          const double weight = std::pow(1 - (r / cut) * (r / cut), 2);   // Tukey: a far pair counts little
          const auto mine = pull(x, e, mid, L), other = pull(y, e, mid, L);
          std::array<double, 12> J;
          for (size_t a = 0; a < 6; a++) { J[a] = mine[a]; J[a + 6] = -other[a]; }
          Pair& pair = found[k][of[best]];
          for (size_t a = 0; a < 12; a++) { for (size_t b = 0; b < 12; b++) pair.A[a * 12 + b] += weight * J[a] * J[b]; pair.b[a] -= weight * J[a] * r; }
          pair.used += weight;
        }
      });
      const size_t m = n * 6;
      std::vector<double> A(m * m), b(m), used(n);
      for (size_t k = 0; k < n; k++) for (size_t h = 0; h < n; h++) {
        const Pair& pair = found[k][h];
        if (pair.used == 0) continue;
        const auto at = [&](size_t a) { return a < 6 ? k * 6 + a : h * 6 + a - 6; };
        for (size_t a = 0; a < 12; a++) { for (size_t c = 0; c < 12; c++) A[at(a) * m + at(c)] += pair.A[a * 12 + c]; b[at(a)] += pair.b[a]; }
        used[k] += pair.used; used[h] += pair.used;
      }
      for (size_t k = 0; k < n; k++) {   // the pull back to the start: a turn counts like a move at distance L
        const V3 w = rot_log(T[k].R), now = move_point(T[k], mid);
        for (size_t a = 0; a < 6; a++) {
          const double hold = (a < 3 ? kHoldTurn : kHoldShift) * std::max(used[k], 1.0);
          A[(k * 6 + a) * (m + 1)] += hold;
          b[k * 6 + a] -= hold * (a < 3 ? w[a] * L : now[a - 3] - mid[a - 3]);
        }
      }
      const std::vector<double> x = solve(std::move(A), std::move(b));
      double step = 0;
      for (size_t k = 0; k < n; k++) {
        const double* d = &x[k * 6];
        const M3 R = rot_exp(d[0] / L, d[1] / L, d[2] / L);
        const V3 c = mul(R, mid), t = mul(R, T[k].t);
        T[k].R = mul(R, T[k].R);
        for (size_t a = 0; a < 3; a++) T[k].t[a] = t[a] + mid[a] - c[a] + d[a + 3];
        for (size_t a = 0; a < 6; a++) step = std::max(step, std::abs(d[a]));
      }
      if (step < 0.003) break;   // mm
    }
  }
  anchor(T, poses.stations, mid);
  return out;
}

void move_stations(Points& p, Poses& poses, const std::vector<Move>& moves, int threads) {
  const size_t frames = poses.cams.size() / 6;
  std::vector<uint32_t> station(frames, kNone);
  const auto put = [](const Move& T, float* q) { const V3 v = move_point(T, {double(q[0]), double(q[1]), double(q[2])}); for (size_t a = 0; a < 3; a++) q[a] = float(v[a]); };
  for (uint32_t k = 0; k < std::min(moves.size(), poses.stations.size()); k++) {
    const Station& s = poses.stations[k];
    for (size_t f = s.first_frame; f < std::min<size_t>(frames, size_t(s.first_frame) + s.frames); f++) { station[f] = k; put(moves[k], &poses.cams[f * 6]); put(moves[k], &poses.cams[f * 6 + 3]); }
  }
  parallel_range(threads, p.size(), [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) if (p.frame[i] < frames && station[p.frame[i]] != kNone) put(moves[station[p.frame[i]]], &p.pos[i * 3]); });
}
}  // namespace scanner::mesh
