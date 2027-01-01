#include "profile/disc_lines.hpp"
#include <cmath>
#include "geometry/rays.hpp"
namespace scanner {
namespace {
constexpr double kBevelMm = 8;   // the edge of the disc slopes down: this far inside it a point may lie below the top
}
DiscLines disc_lines(const std::vector<ProfilePoint>& pairs, const StereoModel& m, const Rigid& tt_from_rig, const TurntableConfig& t, LineAxis axis, size_t lines0, size_t lines1) {
  DiscLines out{std::vector<uint8_t>(lines0, 0), std::vector<uint8_t>(lines1, 0)};
  auto mark = [](std::vector<uint8_t>& v, double line) { const long i = std::lround(line); if (i >= 0 && size_t(i) < v.size()) v[size_t(i)] = 1; };
  for (const ProfilePoint& p : pairs) {
    const cv::Vec3d rig(p.X[0], p.X[1], p.X[2]), X = tt_from_rig * rig;
    const double r = std::hypot(X[0], X[1]), z = X[2];
    const bool disc = z < t.drop_disc_mm && (z > -t.drop_disc_mm || r > t.disc_radius_mm - kBevelMm);
    if (!disc && r <= t.crop_radius_mm) continue;
    const cv::Point2d q = project_cam1(m, rig);
    mark(out.cam0, axis == LineAxis::Rows ? p.v : p.u);
    mark(out.cam1, axis == LineAxis::Rows ? q.y : q.x);
  }
  return out;
}
}  // namespace scanner
