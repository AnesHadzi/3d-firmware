#pragma once
// Is the scanner still calibrated? Looks that change nothing and need no calibration board:
//   camera calibration: the calibration measures its own board pictures and keeps the numbers; measuring the same pictures again
//     must give the same ones, else calib.json is no longer what the board gave. Old pictures cannot show that a camera has moved:
//   cameras moved: the white dots say how far camera 1 has turned since the turntable calibration (cameras_moved.hpp).
//   turntable: where the white dots put the disc, against where the turntable calibration had it.
// The two with dots come with every first pose of a level disc (`scanner check-calib`, station 1 of a scan).
#include <filesystem>
#include <optional>
#include <string>
#include <vector>
#include "calib/board.hpp"
#include "calib/calib_file.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
struct BoardNumbers {
  double size_pct = 0;   // how much too large the board is measured
  double lines_px = 0;   // how far the two cameras disagree about the same corner (across the line it must lie on), rms
  int corners = 0;       // seen by both cameras, all pictures together
};
constexpr int kBoardCorners = 20;        // in both cameras, in one picture: fewer say little about the size
// One picture pair each. Throws CalibError when no pair shows kBoardCorners corners to both cameras.
BoardNumbers measure_board(const StereoModel& m, const BoardConfig& board, const std::vector<std::pair<Detection, Detection>>& pairs);

struct CameraCheck {
  bool ok = false;
  BoardNumbers then, now;   // at the calibration, and with calib.json as it is
  int pictures = 0;
};
constexpr double kBoardSame = 0.01;   // % and px. The same pictures and cameras give the same numbers; the dots' old changes gave 0.14 % and more
// <calib_dir>/board_corners.json: the board corners the calibration used and what it measured with them.
void save_board_numbers(const std::filesystem::path& calib_dir, const CalibFile& calib, const std::vector<std::pair<Detection, Detection>>& pairs);
// nullopt: this calibration was made before the numbers were kept.
std::optional<CameraCheck> check_cameras(const std::filesystem::path& calib_dir, const CalibFile& calib);

struct TurntableCheck {
  bool ok = false;
  double lean_deg = 0;     // of the disc against the calibrated axis
  double center_mm = 0;    // the disc's center: further from or nearer to the axis than calibrated
  double height_mm = 0;    // above where it was
  double rms_px = 0;       // how well the dots fit
  double cam_turn_deg = 0;   // how far the dots say camera 1 has turned since the turntable calibration (not part of ok)
  std::string date;
};
// 19 scans of 2026-12 and 2027-01 that were in order: to 0.7 deg, 0.35 mm, 1.1 mm, 0.5 px. A turntable that had moved: 1.8 deg, 3.4 mm lower.
constexpr double kDiscLeanDeg = 1.0, kDiscCenterMm = 1.0, kDiscHeightMm = 1.5, kDiscRmsPx = 0.8;
TurntableCheck check_turntable(const TurntableCalib& t, const AxisPose& level, double rms_px);

std::string describe(const CameraCheck& c);      // one line for people
std::string describe(const TurntableCheck& c);

// The last look at the turntable lies in <calib_dir> with the calibration it speaks of: a new one ends it.
void note_check(const std::filesystem::path& calib_dir, const CalibFile& calib, const TurntableCheck& c);
std::optional<TurntableCheck> last_turntable_check(const std::filesystem::path& calib_dir, const CalibFile& calib);
}  // namespace scanner
