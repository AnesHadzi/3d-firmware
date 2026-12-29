// Points that are not there: no other station has a point next to them and another station looked through their place.
// The numbers and their reasons: web/reflect.js.
#include <unordered_map>
#include "mesh/cells.hpp"
#include "mesh/mesh.hpp"
namespace scanner::mesh {
namespace {
constexpr double kNear = 0.5, kMargin = 0.6, kOn = 0.15, kBin = 0.0025;
constexpr uint32_t kProof = 20;
constexpr int kWidest = 2048;   // direction bins from the middle of the picture: 79 degrees, further out is not looked at
using V3 = std::array<double, 3>;

// Direction of least spread of a symmetric 3x3 matrix (Jacobi rotations).
V3 smallest(std::array<double, 9> a) {
  std::array<double, 9> v{1, 0, 0, 0, 1, 0, 0, 0, 1};
  constexpr size_t pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
  for (int sweep = 0; sweep < 8; sweep++) for (const auto& [p, q] : pairs) {
    const double apq = a[p * 3 + q];
    if (std::abs(apq) < 1e-15) continue;
    const double th = (a[q * 3 + q] - a[p * 3 + p]) / (2 * apq), t = (th < 0 ? -1 : 1) / (std::abs(th) + std::hypot(th, 1)), c = 1 / std::hypot(t, 1), s = t * c;
    for (size_t k = 0; k < 3; k++) { const double x = a[k * 3 + p], y = a[k * 3 + q]; a[k * 3 + p] = c * x - s * y; a[k * 3 + q] = s * x + c * y; }
    for (size_t k = 0; k < 3; k++) { const double x = a[p * 3 + k], y = a[q * 3 + k]; a[p * 3 + k] = c * x - s * y; a[q * 3 + k] = s * x + c * y; }
    for (size_t k = 0; k < 3; k++) { const double x = v[k * 3 + p], y = v[k * 3 + q]; v[k * 3 + p] = c * x - s * y; v[k * 3 + q] = s * x + c * y; }
  }
  const size_t m = a[0] <= a[4] ? (a[0] <= a[8] ? 0 : 2) : (a[4] <= a[8] ? 1 : 2);
  return {v[m], v[3 + m], v[6 + m]};
}

// What one camera of one station saw: per direction the nearest distance and how many points another station confirms.
struct View {
  V3 C{}, f{}, e1{}, e2{};
  int u0 = 0, v0 = 0, nu = 0, nv = 0;   // the bins held, with a border of one empty bin and one more to look into
  std::vector<double> nearest;
  std::vector<uint32_t> sure;
  bool look(const float* p, int& u, int& v, double& d) const {
    const double x = p[0] - C[0], y = p[1] - C[1], z = p[2] - C[2], w = x * f[0] + y * f[1] + z * f[2];
    if (!(w > 0)) return false;
    const double a = std::floor((x * e1[0] + y * e1[1] + z * e1[2]) / w / kBin), b = std::floor((x * e2[0] + y * e2[1] + z * e2[2]) / w / kBin);
    if (!(std::abs(a) < kWidest && std::abs(b) < kWidest)) return false;
    u = int(a); v = int(b); d = std::sqrt(x * x + y * y + z * z);
    return true;
  }
};
View view_of(const V3& C, const Points& p, const std::vector<uint32_t>& members, const std::vector<uint8_t>& seen) {
  View q;
  q.C = C;
  const auto unit = [](V3 v) { double l = std::hypot(v[0], v[1], v[2]); if (l == 0) l = 1; return V3{v[0] / l, v[1] / l, v[2] / l}; };
  const auto cross = [](const V3& a, const V3& b) { return V3{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]}; };
  q.f = unit({-C[0], -C[1], -C[2]});
  q.e1 = unit(cross(q.f, std::abs(q.f[2]) < 0.9 ? V3{0, 0, 1} : V3{1, 0, 0}));
  q.e2 = cross(q.f, q.e1);
  int u, v, a = kWidest, b = -kWidest, c = kWidest, e = -kWidest;
  double d;
  for (const uint32_t i : members) if (q.look(&p.pos[size_t(i) * 3], u, v, d)) { a = std::min(a, u); b = std::max(b, u); c = std::min(c, v); e = std::max(e, v); }
  if (a > b) return q;
  q.u0 = a - 2; q.v0 = c - 2; q.nu = b - a + 5; q.nv = e - c + 5;
  q.nearest.assign(size_t(q.nu) * size_t(q.nv), 1e300);
  q.sure.assign(q.nearest.size(), 0);
  for (const uint32_t i : members) if (q.look(&p.pos[size_t(i) * 3], u, v, d)) {
    const size_t at = size_t(u - q.u0) * size_t(q.nv) + size_t(v - q.v0);
    q.nearest[at] = std::min(q.nearest[at], d);
    q.sure[at] += seen[i];
  }
  return q;
}

// Takes back the points of `gone` with little proof against them that lie on the surface the other points make around them, from the
// border of a hole inward. by(i): 0 for a point another station confirms, else 1 + its station: unconfirmed points of others do not count.
template <class By> void spare(const Points& p, std::vector<uint8_t>& gone, const std::vector<uint8_t>& proof, int threads, const By& by) {
  constexpr double kFine = 0.3, kReach = 5, kBig = kFine * kReach;
  constexpr int kRounds = 4, kCells = 25;
  const size_t n = p.size();
  std::vector<uint32_t> open;
  for (size_t i = 0; i < n; i++) if (gone[i] && proof[i] < kProof) open.push_back(uint32_t(i));
  if (open.empty()) return;
  KeyIndex around;   // where the surface is needed
  for (const uint32_t i : open) { const uint64_t k = cell_of(&p.pos[size_t(i) * 3], kBig); for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int c = -1; c <= 1; c++) around.add(k + uint64_t(cell_step(a, b, c))); }
  struct Sum { double x = 0, y = 0, z = 0; uint32_t count = 0, by = 0; };
  struct Cube { std::unordered_map<uint64_t, uint32_t> at; std::vector<Sum> sums; };
  std::vector<Cube> cubes(around.size());
  const auto put = [&](uint32_t i, uint32_t cube) {
    const float* q = &p.pos[size_t(i) * 3];
    const uint32_t who = by(i);
    const uint64_t k = uint64_t(cell_step(cell_at(q[0], kFine) + 2048, cell_at(q[1], kFine) + 2048, cell_at(q[2], kFine) + 2048)) * 64 + who;   // 13 bits per axis are enough here
    Cube& c = cubes[cube];
    const auto [it, fresh] = c.at.try_emplace(k, uint32_t(c.sums.size()));
    if (fresh) c.sums.push_back({0, 0, 0, 0, who});
    Sum& s = c.sums[it->second];
    s.x += q[0]; s.y += q[1]; s.z += q[2]; s.count++;
  };
  std::vector<uint32_t> cube(n);
  parallel_range(threads, n, [&](size_t a, size_t b) {
    uint64_t last = kNoKey;
    uint32_t c = kNone;
    for (size_t i = a; i < b; i++) {
      const uint64_t k = cell_of(&p.pos[i * 3], kBig);
      if (k != last) { last = k; c = around.find(k); }
      cube[i] = c;
    }
  });
  for (size_t i = 0; i < n; i++) if (cube[i] != kNone && !gone[i]) put(uint32_t(i), cube[i]);
  const auto on_surface = [&](uint32_t i) {
    const uint32_t me = by(i);
    const double x = p.pos[size_t(i) * 3], y = p.pos[size_t(i) * 3 + 1], z = p.pos[size_t(i) * 3 + 2];
    const uint64_t key = around.keys()[cube[i]];
    int count = 0;
    double sx = 0, sy = 0, sz = 0, xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
    for (int a = -1; a <= 1; a++) for (int b = -1; b <= 1; b++) for (int c = -1; c <= 1; c++) for (const Sum& s : cubes[around.find(key + uint64_t(cell_step(a, b, c)))].sums) {
      if (s.by && s.by != me) continue;
      const double dx = s.x / s.count - x, dy = s.y / s.count - y, dz = s.z / s.count - z;
      if (dx * dx + dy * dy + dz * dz > kBig * kBig) continue;
      count++; sx += dx; sy += dy; sz += dz; xx += dx * dx; xy += dx * dy; xz += dx * dz; yy += dy * dy; yz += dy * dz; zz += dz * dz;
    }
    if (count < kCells) return false;
    const double m = count;
    sx /= m; sy /= m; sz /= m;
    xx = xx / m - sx * sx; xy = xy / m - sx * sy; xz = xz / m - sx * sz; yy = yy / m - sy * sy; yz = yz / m - sy * sz; zz = zz / m - sz * sz;
    const auto [a, b, c] = smallest({xx, xy, xz, xy, yy, yz, xz, yz, zz});
    const double thick = a * a * xx + b * b * yy + c * c * zz + 2 * (a * b * xy + a * c * xz + b * c * yz);   // the spread across the surface, squared
    return thick < 0.1 * 0.1 && std::abs(a * sx + b * sy + c * sz) < kOn;
  };
  for (int r = 0; r < kRounds && !open.empty(); r++) {
    std::vector<uint8_t> back(open.size());
    parallel_range(threads, open.size(), [&](size_t a, size_t b) { for (size_t k = a; k < b; k++) back[k] = on_surface(open[k]); });
    std::vector<uint32_t> rest;
    for (size_t k = 0; k < open.size(); k++) if (back[k]) { gone[open[k]] = 0; put(open[k], cube[open[k]]); } else rest.push_back(open[k]);
    if (rest.size() == open.size()) break;
    open = std::move(rest);
  }
}
}  // namespace

void drop_reflections(Points& p, const Poses& poses, int threads) {
  const size_t n = p.size(), S = poses.stations.size();
  if (!n || S < 2) return;
  std::vector<int16_t> station_of(poses.cams.size() / 6, -1);
  for (size_t s = 0; s < S; s++) for (uint32_t f = 0; f < poses.stations[s].frames; f++) if (poses.stations[s].first_frame + f < station_of.size()) station_of[poses.stations[s].first_frame + f] = int16_t(s);
  std::vector<int16_t> of(n);
  parallel_range(threads, n, [&](size_t a, size_t b) { for (size_t i = a; i < b; i++) of[i] = p.frame[i] < station_of.size() ? station_of[p.frame[i]] : int16_t(-1); });

  // seen again: per cube the first point of every station that has one there
  std::vector<uint8_t> seen(n);
  {
    const Cells cells(n, threads, [&](size_t i) { return of[i] < 0 ? kNoKey : cell_of(&p.pos[i * 3], kNear); });
    std::vector<uint32_t> first(cells.size() * S, kNone);
    for (size_t i = 0; i < n; i++) if (of[i] >= 0) { uint32_t& f = first[cells.of[i] * S + size_t(of[i])]; if (f == kNone) f = uint32_t(i); }
    // the points of a cube one after the other: the cubes around are looked up once
    std::vector<uint32_t> start(cells.size() + 1), order(n);
    for (size_t i = 0; i < n; i++) if (cells.of[i] == kNone) seen[i] = 1; else start[cells.of[i] + 1]++;
    for (size_t c = 0; c < cells.size(); c++) start[c + 1] += start[c];
    { auto at = start; for (size_t i = 0; i < n; i++) if (cells.of[i] != kNone) order[at[cells.of[i]]++] = uint32_t(i); }
    parallel_range(threads, cells.size(), [&](size_t a, size_t b) {
      struct Other { double x, y, z; int s; };
      std::vector<Other> list;
      for (size_t c = a; c < b; c++) {
        list.clear();
        const auto take = [&](uint32_t q) { if (q != kNone) for (size_t s = 0; s < S; s++) if (const uint32_t j = first[q * S + s]; j != kNone) list.push_back({p.pos[size_t(j) * 3], p.pos[size_t(j) * 3 + 1], p.pos[size_t(j) * 3 + 2], int(s)}); };
        const uint64_t key = cells.key(uint32_t(c));
        take(uint32_t(c));
        for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) for (int z = -1; z <= 1; z++) if (x || y || z) take(cells.find(key + uint64_t(cell_step(x, y, z))));
        for (uint32_t k = start[c]; k < start[c + 1]; k++) {
          const size_t i = order[k];
          const double x = p.pos[i * 3], y = p.pos[i * 3 + 1], z = p.pos[i * 3 + 2];
          for (const Other& o : list) if (o.s != of[i]) { const double dx = o.x - x, dy = o.y - y, dz = o.z - z; if (dx * dx + dy * dy + dz * dz <= kNear * kNear) { seen[i] = 1; break; } }
        }
      }
    });
  }

  // seen through: the nearest thing each camera of the other stations saw in the direction of the point
  std::vector<std::vector<uint32_t>> members(S);
  for (size_t i = 0; i < n; i++) if (of[i] >= 0) members[size_t(of[i])].push_back(uint32_t(i));
  std::vector<View> views(S * 2);
  parallel_jobs(threads, S * 2, [&](size_t j) {
    const auto& m = members[j / 2];
    if (m.empty()) return;
    const float* c = &poses.cams[size_t(p.frame[m[0]]) * 6 + (j % 2) * 3];
    if (std::isfinite(c[0]) && std::isfinite(c[1]) && std::isfinite(c[2])) views[j] = view_of({c[0], c[1], c[2]}, p, m, seen);
  });
  members.clear();
  std::vector<uint8_t> gone(n), proof(n);
  parallel_range(threads, n, [&](size_t a, size_t b) {
    for (size_t i = a; i < b; i++) {
      if (seen[i]) continue;
      for (size_t j = 0; j < views.size() && proof[i] < kProof; j++) {
        const View& q = views[j];
        int u, v;
        double d;
        if (int(j / 2) == of[i] || !q.nu || !q.look(&p.pos[i * 3], u, v, d)) continue;
        u -= q.u0; v -= q.v0;
        if (u < 1 || v < 1 || u >= q.nu - 1 || v >= q.nv - 1) continue;
        double first = 1e300;   // the nearest in the bins around too: an edge close by protects the point
        uint32_t sure = 0;
        for (int x = -1; x <= 1; x++) for (int y = -1; y <= 1; y++) { const size_t at = size_t(u + x) * size_t(q.nv) + size_t(v + y); first = std::min(first, q.nearest[at]); sure += q.sure[at]; }
        if (first == 1e300 || !(first > d + kMargin)) continue;
        gone[i] = 1;
        proof[i] = uint8_t(std::max<uint32_t>(proof[i], std::min(sure, kProof)));
      }
    }
  });
  spare(p, gone, proof, threads, [&](uint32_t i) { return seen[i] ? 0u : uint32_t(of[i] + 1); });
  for (auto& g : gone) g = !g;
  keep_only(p, gone, threads);
}
}  // namespace scanner::mesh
