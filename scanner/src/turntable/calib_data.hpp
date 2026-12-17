#pragma once
#include <string>
#include <vector>
#include "turntable/residual_field.hpp"
#include "turntable/dot_table.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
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
  double rms_raw_px = 0;      // the same without the residual field (what the camera model alone leaves)
  ResidualField field[2];     // per camera: subtracted from every measured dot center
  std::vector<int> dot_sights;   // how many frames saw each dot (kept for the report)
  std::string date;
};
}  // namespace scanner
