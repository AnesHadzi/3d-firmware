#include "turntable/dot_table.hpp"
#include <cmath>
namespace scanner {
DotTable nominal_table(const TurntableGeometry& g) {
  DotTable t;
  const double b = g.bevel_deg * CV_PI / 180;
  for (int i = 0; i < g.n_dots; ++i) {
    const double a = 2 * CV_PI * i / g.n_dots;
    const cv::Vec3d rad(std::cos(a), std::sin(a), 0);
    TableDot d;
    d.X = g.ring_radius_mm * rad + cv::Vec3d(0, 0, g.ring_z_mm);
    d.n = std::cos(b) * rad + cv::Vec3d(0, 0, std::sin(b));
    d.large = g.index_every > 0 && i % g.index_every == 0;
    d.radius = d.large ? g.index_radius_mm : g.dot_radius_mm;
    t.dots.push_back(d);
  }
  return t;
}
void dot_rim(const TableDot& d, int n, std::vector<cv::Vec3d>& out) {
  out.clear();
  // u: horizontal tangent of the ring when the dot is on a ring (n is never vertical for a bevel); v completes the frame.
  cv::Vec3d u = cv::Vec3d(0, 0, 1).cross(d.n);
  const double l = cv::norm(u);
  u = l > 1e-9 ? u * (1 / l) : cv::Vec3d(1, 0, 0);
  const cv::Vec3d v = d.n.cross(u);
  for (int k = 0; k < n; ++k) {
    const double a = 2 * CV_PI * k / n;
    out.push_back(d.X + d.radius * (std::cos(a) * u + std::sin(a) * v));
  }
}
}  // namespace scanner
