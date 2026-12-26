#include "turntable/center_offset.hpp"
#include <cmath>
namespace scanner {
bool disc_off_its_axis(const cv::Vec2d& offset, const cv::Vec3d& shift_mm) {
  return std::abs(std::hypot(shift_mm[0], shift_mm[1]) - cv::norm(offset)) > kMaxAxisErrorMm;
}
cv::Vec2d center_offset(const std::vector<Rigid>& poses, const Rigid& axis_from_rig) {
  cv::Vec2d sum(0, 0);
  for (const Rigid& T : poses) {
    const AxisPose a = axis_pose(axis_from_rig, T);
    const double th = a.theta_deg * CV_PI / 180, c = std::cos(th), s = std::sin(th);
    sum += cv::Vec2d(c * a.shift_mm[0] + s * a.shift_mm[1], -s * a.shift_mm[0] + c * a.shift_mm[1]);
  }
  return poses.empty() ? sum : sum * (1.0 / double(poses.size()));
}
std::optional<double> home_move_deg(const cv::Vec2d& offset, const Rigid& axis_from_rig, double theta_deg) {
  if (cv::norm(offset) < kMinCenterOffsetMm) return std::nullopt;
  // Camera 0 is the rig's origin, so axis_from_rig.t is where it stands in the axis frame.
  const double camera = std::atan2(axis_from_rig.t[1], axis_from_rig.t[0]), mark = std::atan2(offset[1], offset[0]);
  return std::remainder(theta_deg - (camera - mark) * 180 / CV_PI, 360.0);
}
}  // namespace scanner
