#pragma once
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>
#include "geometry/ply.hpp"
namespace scanner {
// Runs while a scan streams: a point within radius_mm of an earlier point (the nearest one) is merged into it: their
// mean position weighted by the points' weights, the weight is the sum. A point with none near it is appended; a merged
// one moves the earlier point a little (an in-place update of that vertex), so the cloud grows with the surface
// covered, not with the number of hits, and the noise of a position (a laser line is wider than a pixel and its center
// is not exactly the same twice) does not spawn new points. Source/frame/pixel/color are those of the heaviest point.
class PointMerger {
public:
  struct Batch {
    std::vector<ProfilePoint> fresh;                        // new vertices, appended in order
    std::vector<std::pair<size_t, ProfilePoint>> updated;   // earlier vertices (index) with their new value
  };
  explicit PointMerger(double radius_mm) : r_(radius_mm) {}
  // Adds the points; the result is what to write to the file. `base` is the vertex count in the file now.
  void add(const std::vector<ProfilePoint>& pts, Batch& out);
  size_t size() const { return cells_.size(); }
private:
  struct Cell { ProfilePoint p; double sx, sy, sz, wsum; };
  double r_;
  std::unordered_multimap<uint64_t, uint32_t> index_;   // cube (edge r) of the point when it was added -> vertex index
  std::vector<Cell> cells_;
};
}  // namespace scanner
