#include "turntable/rigid.hpp"
#include <cmath>
#include <opencv2/calib3d.hpp>
namespace scanner {
namespace {
cv::Matx33d skew(const cv::Vec3d& v) { return {0, -v[2], v[1], v[2], 0, -v[0], -v[1], v[0], 0}; }
}
cv::Matx33d rot_exp(const cv::Vec3d& w) {
  const double a = cv::norm(w);
  const cv::Matx33d K = skew(w);
  if (a < 1e-9) return cv::Matx33d::eye() + K;
  return cv::Matx33d::eye() + (std::sin(a) / a) * K + ((1 - std::cos(a)) / (a * a)) * (K * K);
}
cv::Vec3d rot_log(const cv::Matx33d& R) {
  cv::Vec3d w;
  cv::Rodrigues(R, w);
  return w;
}
Rigid rigid_from_columns(const cv::Vec3d& x, const cv::Vec3d& y, const cv::Vec3d& z, const cv::Vec3d& o) {
  return Rigid{cv::Matx33d(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]), o};
}
Rigid rigid_pow(const Rigid& step, double s) { return Rigid{rot_exp(s * rot_log(step.R)), s * step.t}; }

bool project_pixel(const CameraModel& cam, const cv::Vec3d& Xc, cv::Vec2d& px) {
  if (Xc[2] < 1.0) return false;
  const double x = Xc[0] / Xc[2], y = Xc[1] / Xc[2], r2 = x * x + y * y;
  const auto& d = cam.dist;
  const double k1 = d.size() > 0 ? d[0] : 0, k2 = d.size() > 1 ? d[1] : 0, p1 = d.size() > 2 ? d[2] : 0,
               p2 = d.size() > 3 ? d[3] : 0, k3 = d.size() > 4 ? d[4] : 0;
  const double rad = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
  const double xd = x * rad + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
  const double yd = y * rad + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
  px = {cam.K(0, 0) * xd + cam.K(0, 2), cam.K(1, 1) * yd + cam.K(1, 2)};
  return true;
}
Rigid cam_from_rig(const StereoModel& m, int cam) { return cam == 0 ? Rigid{} : Rigid{m.R, m.T}; }

Rigid turned_pose(const Rigid& axis_from_rig, const Rigid& rig_from_tt, double deg) {
  const Rigid turn{rot_exp({0, 0, deg * CV_PI / 180}), {0, 0, 0}};
  return axis_from_rig.inverse() * turn * axis_from_rig * rig_from_tt;
}
Rigid tilted_axis(const Rigid& axis_from_rig, const Rigid& first, const Rigid& tilted) {
  return axis_from_rig * (tilted * first.inverse()).inverse();
}
double tilt_between(const Rigid& first, const Rigid& tilted) { return cv::norm(rot_log((tilted * first.inverse()).R)) * 180 / CV_PI; }
AxisPose axis_pose(const Rigid& axis_from_rig, const Rigid& rig_from_tt) {
  const Rigid P = axis_from_rig * rig_from_tt;
  AxisPose a;
  a.shift_mm = P.t;
  const cv::Vec3d zi = P.R * cv::Vec3d(0, 0, 1);
  const cv::Vec3d ax = cv::Vec3d(0, 0, 1).cross(zi);
  const double s = cv::norm(ax), c = zi[2];
  const double ang = std::atan2(s, c);
  const cv::Vec3d tilt_vec = s > 1e-12 ? ax * (ang / s) : cv::Vec3d(0, 0, 0);
  a.tilt_deg = ang * 180 / CV_PI;
  a.tilt_x_deg = tilt_vec[0] * 180 / CV_PI;
  a.tilt_y_deg = tilt_vec[1] * 180 / CV_PI;
  const cv::Matx33d twist = rot_exp(tilt_vec).t() * P.R;   // pure turn about z
  a.theta_deg = std::atan2(twist(1, 0), twist(0, 0)) * 180 / CV_PI;
  return a;
}
}  // namespace scanner
