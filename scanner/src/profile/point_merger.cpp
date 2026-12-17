#include "profile/point_merger.hpp"
#include <algorithm>
#include <cmath>
namespace scanner {
void PointMerger::add(const std::vector<ProfilePoint>& pts, Batch& out) {
  constexpr int64_t kOff = 1 << 20;   // 21 bits per axis: 2M cubes of r, far more than a scan volume
  auto cube = [&](float v) { return int64_t(std::floor(double(v) / r_)) + kOff; };
  auto key = [](int64_t x, int64_t y, int64_t z) {
    if (x < 0 || y < 0 || z < 0 || x >= 2 * kOff || y >= 2 * kOff || z >= 2 * kOff) return ~uint64_t(0);
    return (uint64_t(x) << 42) | (uint64_t(y) << 21) | uint64_t(z);
  };
  const size_t base = cells_.size();
  std::unordered_map<size_t, size_t> upd;   // vertex index -> position in out.updated
  for (const ProfilePoint& p : pts) {
    const int64_t cx = cube(p.X[0]), cy = cube(p.X[1]), cz = cube(p.X[2]);
    const double w = std::max(double(p.weight), 1e-9);
    // The nearest earlier point within r: it is in this cube or one of its 26 neighbors (a point stays within r of
    // the cube it was added in).
    size_t best = cells_.size();
    double best_d2 = r_ * r_;
    for (int dx = -1; dx <= 1; ++dx)
      for (int dy = -1; dy <= 1; ++dy)
        for (int dz = -1; dz <= 1; ++dz) {
          const auto range = index_.equal_range(key(cx + dx, cy + dy, cz + dz));
          for (auto it = range.first; it != range.second; ++it) {
            const Cell& c = cells_[it->second];
            const double ex = c.sx / c.wsum - p.X[0], ey = c.sy / c.wsum - p.X[1], ez = c.sz / c.wsum - p.X[2];
            const double d2 = ex * ex + ey * ey + ez * ez;
            if (d2 <= best_d2) { best_d2 = d2; best = it->second; }
          }
        }
    if (best == cells_.size()) {
      index_.emplace(key(cx, cy, cz), uint32_t(cells_.size()));
      cells_.push_back({p, w * p.X[0], w * p.X[1], w * p.X[2], w});
      out.fresh.push_back(p);
      continue;
    }
    Cell& c = cells_[best];
    c.sx += w * p.X[0]; c.sy += w * p.X[1]; c.sz += w * p.X[2]; c.wsum += w;
    const float total = c.p.weight + p.weight;
    if (p.weight > c.p.weight) c.p = p;   // source, frame, pixel, color of the heaviest
    c.p.weight = total;
    c.p.X = cv::Vec3f(float(c.sx / c.wsum), float(c.sy / c.wsum), float(c.sz / c.wsum));
    if (best >= base) { out.fresh[best - base] = c.p; continue; }   // not written yet
    auto u = upd.find(best);
    if (u == upd.end()) { upd.emplace(best, out.updated.size()); out.updated.emplace_back(best, c.p); }
    else out.updated[u->second].second = c.p;
  }
}
}  // namespace scanner
