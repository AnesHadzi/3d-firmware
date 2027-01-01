#pragma once
// The two cameras do not stay where the camera calibration found them: while the scanner warms up, camera 1 turns against
// camera 0 by some 0.05 deg (0.8 px of dot error; a tilt of 0.15 deg and 0.2 mm in the disc's pose). The dots show it:
// seen by both cameras, they fit only when camera 1 is turned back. It is measured with the dots at every station and REPORTED.
// Nothing is corrected by it: what the cameras are is for the board to say (calib/calib_checks.hpp, the camera calibration).
#include <vector>
#include "geometry/camera_model.hpp"
#include "turntable/pose_solve.hpp"
namespace scanner {
// The cameras after camera 1 has turned by `turn` (rotation vector, rad, in camera 1's frame).
StereoModel turn_cam1(const StereoModel& m, const cv::Vec3d& turn);
constexpr double kCam1TurnSigmaDeg = 0.1;   // about how far camera 1 may have turned: holds the turn near 0 where the dots say little
constexpr double kMaxCam1TurnDeg = 0.5;     // more is not warming up: the cameras were moved

struct StationFit {
  bool ok = false;             // false: too few dots in one of the cameras, no fit, or a turn beyond kMaxCam1TurnDeg
  Rigid pose;                  // rig <- turntable
  cv::Vec3d cam1_turn{0, 0, 0};
  double rms_px = 0;           // of the measurements used
  int used = 0;
};
// The disc's pose and camera 1's turn together, from the dots of a disc that stands still (of any number of frames).
StationFit fit_station(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, const Rigid& init, const SolveParams& p);

// The turntable calibration as one problem: every dot, the pose of every frame and camera 1's turn, all at once. Going
// round them one at a time stops short. In: a good start. The table comes back in a frame a little off its own.
// turn_camera false: the cameras stay as they are. A turn of camera 1 sideways and the size of the disc look nearly the same to the
// dots (2027-01-01: 0.024 deg = 0.13 % in size, for 0.012 px in the fit), and the size is the board's to say.
void fit_turn(const StereoModel& m, DotTable& table, std::vector<Rigid>& poses, const std::vector<std::vector<DotMeas>>& meas,
              cv::Vec3d& cam1_turn, const SolveParams& p, bool turn_camera = true);
}  // namespace scanner
