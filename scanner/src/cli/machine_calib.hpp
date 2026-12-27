#pragma once
// The second part of the turntable calibration: how noisy the dot pose is, and where the tilt arm's axis is.
#include "calib/calib_file.hpp"
#include "common/config.hpp"
namespace scanner {
class MotorBoard;
// false (with a message): a stopped calibration left the arm tilted, so its position must not be taken as level.
bool machine_calib_may_start(const Config& cfg, MotorBoard& board);
// The disc stands still and empty, the arm level, the turn calibration is in `calib`. With a motor board the arm is
// tilted and calib.turntable->tilt_axis is set; the caller saves.
void machine_calib(const Config& cfg, CalibFile& calib, MotorBoard* board);
}  // namespace scanner
