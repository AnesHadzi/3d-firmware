#pragma once
#include <optional>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "turntable/dot_table.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
// The line the tilt arm turns about, in the rig frame: the point p on it nearest the origin, the direction u.
struct TiltAxis {
  cv::Vec3d p{0, 0, 0}, u{1, 0, 0};
  double scale = 1;         // turned / commanded angle, for the log only: the dots measure the angle
  double residual_mm = 0;   // the largest dot error of the tilt calibration
};
// What the turntable calibration stores in calib.json ("turntable").
struct TurntableCalib {
  DotTable table;             // every dot's position in the turntable frame (z = rotation axis, x through dot 0, origin on the axis at the top plane)
  Rigid rig_from_axis;        // the mean rotation axis in the rig frame: z = axis, origin on it, x = turntable x at the first frame
  double ring_radius_mm = 0;  // fitted dot ring radius (CAD 87.5); a large difference means the baseline calibration is off
  double rms_px = 0;          // dot reprojection error over the calibration turn
  int frames = 0;             // frames used
  double turn_deg = 0;        // angle covered
  double tilt_std_deg = 0;    // wobble of the turntable's axis around its mean over the turn
  double shift_std_mm = 0;    // sideways wobble of the turntable's origin
  cv::Vec2d center_offset_mm{0, 0};   // the disc center from the axis, disc frame: says which quarter turn (center_offset.hpp)
  std::vector<int> dot_sights;   // how many frames saw each dot (kept for the report)
  std::string date;
  std::optional<Rigid> disc_on_axis;    // the disc in the axis frame at turn 0; absent: calibrated before it was stored
  std::optional<TiltAxis> tilt_axis;    // absent: no tilt calibration (no motor board)
  bool cam1_fitted = false;             // the dots were fitted together with camera 1's turn: a scan may then do the same (camera_drift.hpp)
  cv::Vec3d cam1_turn{0, 0, 0};         // what the fit found; the caller turns the camera model by it (not stored)
  double play_deg = 0, play_mm = 0;     // the largest distance of a calibration frame from axis + disc (report only, not stored)
};
}  // namespace scanner
