#pragma once
// Local synthetic rig for the calibration tests (same numbers as Task 4's make_rig, kept here so Task 5 is independent).
// World: origin = aim point, X horizontal (camera separation), Y down, Z away from the cameras. Laser plane X = 0.
// Two cameras 60 deg apart, each 30 deg from the laser plane, 239 mm from the origin, sensor portrait
// (camera x axis = world vertical, so the vertical laser line runs along the 1456 px image axis).
#include <cmath>
#include <opencv2/calib3d.hpp>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
namespace scanner::calibtest {
struct WorldCam { cv::Matx33d R_wc; cv::Vec3d C; };   // X_cam = R_wc (X_w - C)
struct Rig { StereoModel model; WorldCam w0, w1; };

inline CameraModel make_cam(bool distortion = true) {
  CameraModel c;
  c.K = cv::Matx33d(1159.4, 0, 727.5, 0, 1159.4, 543.5, 0, 0, 1);
  c.dist = {distortion ? -0.05 : 0.0, 0, 0, 0, 0};
  c.size = cv::Size(1456, 1088);
  return c;
}

inline WorldCam world_cam(double side) {   // side = -1 (cam0) or +1 (cam1)
  const double a = 30.0 * CV_PI / 180.0, dist = 239.0;
  WorldCam w;
  w.C = cv::Vec3d(side * dist * std::sin(a), 0, -dist * std::cos(a));
  const cv::Vec3d z = -w.C * (1.0 / cv::norm(w.C));
  const cv::Vec3d x(0, 1, 0);
  const cv::Vec3d y = z.cross(x);
  w.R_wc = cv::Matx33d(x[0], x[1], x[2], y[0], y[1], y[2], z[0], z[1], z[2]);
  return w;
}

inline Rig make_rig(bool distortion = true) {
  Rig r;
  r.w0 = world_cam(-1); r.w1 = world_cam(+1);
  r.model.cam0 = make_cam(distortion); r.model.cam1 = make_cam(distortion);
  r.model.R = r.w1.R_wc * r.w0.R_wc.t();
  r.model.T = r.w1.R_wc * (r.w0.C - r.w1.C);
  return r;
}

inline cv::Matx33d rot(const cv::Vec3d& axis_angle) { cv::Matx33d R; cv::Rodrigues(axis_angle, R); return R; }

// Board pose in the world: center offset (mm), tilt about world X (deg), yaw about world Y (deg).
// Base orientation: board x along world Y (vertical), board z away from the cameras.
struct BoardPose { cv::Matx33d R_wb; cv::Vec3d o_w; };
inline BoardPose board_pose(const BoardConfig& b, const cv::Vec3d& center_w, double tilt_deg, double yaw_deg) {
  const cv::Matx33d base(0, -1, 0,
                         1, 0, 0,
                         0, 0, 1);   // columns: x_b = (0,1,0), y_b = (-1,0,0), z_b = (0,0,1)
  const double d2r = CV_PI / 180.0;
  const cv::Matx33d Rwb = rot({0, yaw_deg * d2r, 0}) * rot({tilt_deg * d2r, 0, 0}) * base;
  const cv::Vec3d half(0.5 * b.cols * b.square_x_mm, 0.5 * b.rows * b.square_y_mm, 0);
  return {Rwb, center_w - Rwb * half};
}
// rvec/tvec of the board in a camera.
inline void board_in_cam(const BoardPose& p, const WorldCam& w, cv::Vec3d& rvec, cv::Vec3d& tvec) {
  cv::Rodrigues(w.R_wc * p.R_wb, rvec);
  tvec = w.R_wc * (p.o_w - w.C);
}
}  // namespace scanner::calibtest
