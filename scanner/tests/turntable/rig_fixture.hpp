#pragma once
#include <cmath>
#include "geometry/camera_model.hpp"
#include "turntable/dot_table.hpp"
#include "turntable/rigid.hpp"
#include "turntable/synthetic_dots.hpp"
namespace scanner::testrig {
// Two cameras 184 mm apart looking down at a turntable 250 mm away (axis up, cameras 30 deg above the disc).
inline StereoModel stereo() {
  StereoModel m;
  for (CameraModel* c : {&m.cam0, &m.cam1}) {
    c->K = cv::Matx33d(1800, 0, 728, 0, 1800, 544, 0, 0, 1);
    c->dist = {-0.3, 0.1, 0.001, 0.001, 0.0};
    c->size = {1456, 1088};
  }
  const cv::Vec3d C1(-170, -30, 60), P(0, 0, 250);
  const cv::Vec3d z1 = cv::normalize(P - C1), x1 = cv::normalize(cv::Vec3d(0, 1, 0).cross(z1)), y1 = z1.cross(x1);
  m.R = cv::Matx33d(x1[0], x1[1], x1[2], y1[0], y1[1], y1[2], z1[0], z1[1], z1[2]);
  m.T = -(m.R * C1);
  return m;
}
// Turntable pose in the rig frame (= cam0): axis up in the world, 30 deg camera elevation.
inline Rigid tt_pose(double theta_deg = 0, cv::Vec3d wobble_rv = {0, 0, 0}, cv::Vec3d shift = {0, 0, 0}) {
  const double e = 30 * CV_PI / 180;
  const cv::Vec3d zt(0, -std::cos(e), -std::sin(e)), xt(1, 0, 0), yt = zt.cross(xt);
  Rigid base = rigid_from_columns(xt, yt, zt, cv::Vec3d(0, 0, 250) + shift);
  const Rigid spin{rot_exp({0, 0, theta_deg * CV_PI / 180}), {0, 0, 0}};
  const Rigid wob{rot_exp(wobble_rv), {0, 0, 0}};
  return base * wob * spin;
}
inline Image16 render(const StereoModel& m, int cam, const Rigid& T, const DotTable& table, const DotRender& r = {}) {
  return render_dots(cam == 0 ? m.cam0 : m.cam1, cam_from_rig(m, cam) * T, table, r);
}
}  // namespace scanner::testrig
