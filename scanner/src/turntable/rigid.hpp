#pragma once
#include <optional>
#include <opencv2/core.hpp>
#include "geometry/camera_model.hpp"
namespace scanner {
// Rigid transform x' = R x + t. Small and header-only: it is used per frame on the scan path.
struct Rigid {
  cv::Matx33d R = cv::Matx33d::eye(); cv::Vec3d t{0, 0, 0};
  cv::Vec3d operator*(const cv::Vec3d& x) const { return R * x + t; }
  Rigid operator*(const Rigid& o) const { return Rigid{R * o.R, R * o.t + t}; }   // this after o
  Rigid inverse() const { const cv::Matx33d Rt = R.t(); return Rigid{Rt, -(Rt * t)}; }
};
cv::Matx33d skew(const cv::Vec3d& v);              // skew(v) * x = v cross x
cv::Matx33d rot_exp(const cv::Vec3d& w);           // rotation vector -> matrix (Rodrigues, small-angle safe)
cv::Vec3d rot_log(const cv::Matx33d& R);           // matrix -> rotation vector
Rigid rigid_from_columns(const cv::Vec3d& x, const cv::Vec3d& y, const cv::Vec3d& z, const cv::Vec3d& origin);
// Pose scaled in time: the motion `step` (a rigid change per frame) taken s times (s may be fractional).
Rigid rigid_pow(const Rigid& step, double s);
// Pixel of a point given in the camera frame (distortion model of OpenCV: k1 k2 p1 p2 k3). false if behind the camera.
bool project_pixel(const CameraModel& cam, const cv::Vec3d& Xc, cv::Vec2d& px);
// Camera frame <- rig frame: identity for cam0, (R, T) for cam1.
Rigid cam_from_rig(const StereoModel& m, int cam);

// Turntable motion split against the calibrated axis frame N (z = rotation axis, origin on it):
// pose P = N^-1 * T maps turntable coordinates to the axis frame; P.R = R_tilt * Rz(theta).
struct AxisPose {
  double theta_deg = 0;           // turn about the axis, wrapped to (-180, 180]
  double tilt_deg = 0;            // angle between the turntable's z and the axis
  double tilt_x_deg = 0, tilt_y_deg = 0;   // the tilt as a rotation vector about x and y of N (small angles)
  cv::Vec3d shift_mm{0, 0, 0};    // turntable origin in N: x, y = sideways wobble, z = height
};
AxisPose axis_pose(const Rigid& axis_from_rig, const Rigid& rig_from_tt);
// The pose of the same disc after it has turned by deg about the calibrated axis.
Rigid turned_pose(const Rigid& axis_from_rig, const Rigid& rig_from_tt, double deg);
// The tilt arm moved while the turntable stood still: first -> tilted is the arm's motion, and the axis went with it.
Rigid tilted_axis(const Rigid& axis_from_rig, const Rigid& first, const Rigid& tilted);
double tilt_between(const Rigid& first, const Rigid& tilted);   // the angle of that motion, degrees
}  // namespace scanner
