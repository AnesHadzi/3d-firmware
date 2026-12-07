#include "synthetic_rig.hpp"
#include <cmath>
#include <random>
#include <set>
#include "geometry/rays.hpp"
namespace scanner::test {
namespace {
constexpr double kDist = 239.0;
constexpr double kHalfAngle = 30.0 * CV_PI / 180.0;

// World -> camera rotation for a camera at C looking at the origin with image y = world y.
cv::Matx33d look_at_origin(const cv::Vec3d& C) {
  const cv::Vec3d z = cv::normalize(-C), y(0, 1, 0), x = y.cross(z);
  return {x[0], x[1], x[2], y[0], y[1], y[2], z[0], z[1], z[2]};
}
struct World { cv::Vec3d C0, C1; cv::Matx33d R0, R1; };
World world() {
  World w;
  w.C0 = {-kDist * std::sin(kHalfAngle), 0, -kDist * std::cos(kHalfAngle)};
  w.C1 = {kDist * std::sin(kHalfAngle), 0, -kDist * std::cos(kHalfAngle)};
  w.R0 = look_at_origin(w.C0);
  w.R1 = look_at_origin(w.C1);
  return w;
}
cv::Vec3d world_to_rig(const World& w, const cv::Vec3d& Xw) { return w.R0 * (Xw - w.C0); }
cv::Vec3d profile_point(double y, double h) { return {0, y, -(25.0 + 10.0 * (y / h) * (y / h))}; }
}  // namespace

SyntheticRig make_rig(bool distortion) {
  const World w = world();
  CameraModel cam;
  cam.K = cv::Matx33d(1159.4, 0, 727.5, 0, 1159.4, 543.5, 0, 0, 1);
  cam.dist = {distortion ? -0.05 : 0.0, 0, 0, 0, 0};
  cam.size = {1456, 1088};
  SyntheticRig rig;
  rig.model.cam0 = cam;
  rig.model.cam1 = cam;
  rig.model.R = w.R1 * w.R0.t();
  rig.model.T = w.R1 * (w.C0 - w.C1);
  rig.plane.n = w.R0 * cv::Vec3d(1, 0, 0);
  rig.plane.d = -cv::Vec3d(1, 0, 0).dot(w.C0);
  rig.plane.rms_mm = 0.0;
  rig.plane.n_points = 0;
  rig.aim_point = world_to_rig(w, {0, 0, 0});
  return rig;
}

std::vector<cv::Vec3d> plane_points(const SyntheticRig& rig, int n, double h) {
  const World w = world();
  auto row_of = [&](double y) { return project_cam0(rig.model, world_to_rig(w, profile_point(y, h))).y; };
  const double v_lo = row_of(-h), v_hi = row_of(h);   // rows grow with y
  const long r_lo = long(std::ceil(v_lo)), r_hi = long(std::floor(v_hi));
  std::set<long> rows;
  for (int i = 0; i < n; ++i)
    rows.insert(n == 1 ? (r_lo + r_hi) / 2 : std::lround(r_lo + double(i) * double(r_hi - r_lo) / double(n - 1)));
  std::vector<cv::Vec3d> out;
  for (long r : rows) {   // bisection for y with row_of(y) == r
    double a = -h - 1.0, b = h + 1.0;
    for (int it = 0; it < 200 && b - a > 1e-13; ++it) {
      const double m = 0.5 * (a + b);
      (row_of(m) < double(r) ? a : b) = m;
    }
    out.push_back(world_to_rig(w, profile_point(0.5 * (a + b), h)));
  }
  return out;
}

Peaks peaks_from_points(const SyntheticRig& rig, int cam, const std::vector<cv::Vec3d>& X, LineAxis axis,
                        double noise_px, uint64_t seed) {
  const CameraModel& cm = cam == 0 ? rig.model.cam0 : rig.model.cam1;
  const size_t n_lines = size_t(axis == LineAxis::Rows ? cm.size.height : cm.size.width);
  Peaks p;
  p.axis = axis;
  p.pos.assign(n_lines, NAN);
  p.value.assign(n_lines, 0.0);
  p.width.assign(n_lines, 0);
  p.col.assign(n_lines, 0);
  p.fwhm.assign(n_lines, NAN);
  p.reason.assign(n_lines, Reason::NoLaser);
  p.clipped.assign(n_lines, 0);
  std::vector<double> off(n_lines, 1e9);
  for (const auto& x : X) {
    const cv::Point2d q = cam == 0 ? project_cam0(rig.model, x) : project_cam1(rig.model, x);
    const double line = axis == LineAxis::Rows ? q.y : q.x, pos = axis == LineAxis::Rows ? q.x : q.y;
    const long L = std::lround(line);
    if (L < 0 || L >= long(n_lines)) continue;
    const double o = std::abs(line - double(L));
    if (o >= off[size_t(L)]) continue;
    off[size_t(L)] = o;
    p.pos[size_t(L)] = pos;
    p.reason[size_t(L)] = Reason::Ok;
    p.value[size_t(L)] = 400;
    p.width[size_t(L)] = 3;
    p.fwhm[size_t(L)] = 3.0;
  }
  std::mt19937_64 rng(seed);
  std::normal_distribution<double> nd(0.0, noise_px > 0 ? noise_px : 1.0);
  for (size_t i = 0; i < n_lines; ++i) {
    if (p.reason[i] != Reason::Ok) continue;
    if (noise_px > 0) p.pos[i] += nd(rng);
    p.col[i] = int(std::lround(p.pos[i]));
  }
  return p;
}
}  // namespace scanner::test
