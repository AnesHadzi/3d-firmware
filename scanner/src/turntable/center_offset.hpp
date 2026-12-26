#pragma once
#include <optional>
#include <vector>
#include <opencv2/core.hpp>
#include "turntable/rigid.hpp"
namespace scanner {
// Which way up the dot numbering is. The four large index dots are alike, so the dots alone give the turn only up to a
// quarter turn. The disc's center sits off the motor axis (2.6 mm on the prototype), and the direction of that offset
// turns with the disc: it is an absolute angle mark that needs no motor position and nothing kept from earlier scans.
// NOTE for the product: a production disc carries a physical 0 mark (one dot that differs), which replaces this. A disc
// centered better than kMinCenterOffsetMm has no usable offset, and then only the dot fit is left.
constexpr double kMinCenterOffsetMm = 1.0;   // the measured offset moves by about 0.4 mm over a turn and with the load
// The disc's center turns around the motor axis at the calibrated distance. Much further or nearer means that the
// turntable or a camera has moved since the calibration: the offset's direction then says nothing.
constexpr double kMaxAxisErrorMm = 3.0;
bool disc_off_its_axis(const cv::Vec2d& offset, const cv::Vec3d& shift_mm);
// The disc's center from the axis, in the disc's own frame (mm): the mean over poses of the shift turned back by the turn.
cv::Vec2d center_offset(const std::vector<Rigid>& poses, const Rigid& axis_from_rig);
// MOVE degrees that bring the disc home: offset toward camera 0, whatever the dot table's numbering. MOVE +d changes the
// turn angle by -d. Nothing when the offset is too small to mean anything.
std::optional<double> home_move_deg(const cv::Vec2d& offset, const Rigid& axis_from_rig, double theta_deg);
}  // namespace scanner
