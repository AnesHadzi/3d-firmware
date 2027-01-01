#pragma once
// The work of `pose` and `scan-pose` on already-open cameras, so `scan` can run both without reopening them.
#include <filesystem>
#include <optional>
#include <string>
#include <vector>
#include "calib/calib_file.hpp"
#include "cli/commands.hpp"
#include "common/config.hpp"
#include "turntable/pose_solve.hpp"
namespace scanner {
class LaserSheet;
class CaptureController;
class Servo;
struct LaserExposure { double exposure_us = 0, gain = 1; };
struct ScanArgs {
  std::filesystem::path out_dir, pose_file;
  bool append = false;   // the next station: continues the scan in out_dir
  double seconds = 0, line_test_s = 0;   // seconds > 0: the scan ends by itself after that long
  size_t max_points = kDefaultMaxScanPoints;
  LaserSheet* sheet = nullptr;   // the swept laser's axis, kept over the stations of a scan (used with a servo only)
  std::optional<LaserExposure>* exposure = nullptr;   // capture.auto_exposure: chosen at the first station, kept for the others
  std::vector<std::string>* notes = nullptr;   // what the user should know, told again at the end of the scan
};
// Where a measurement records its dots (test record, see turntable/dot_log.hpp).
struct DotLogTo { std::filesystem::path file; int run = 0; bool append = false; };
// start: where the motors put the disc (rig <- disc): the dots are looked for there, with no search of the whole image.
// dots: receives the dots the pose rests on, of every frame of the still window.
// expect_deg: the turn the disc should be at (the motor turned it from a known pose): it then picks the quarter turn,
// not the disc's offset.
int measure_pose(const Config& cfg, const CalibFile& calib, CaptureController& ctl, const std::filesystem::path& out_json,
                 const DotLogTo* log = nullptr, std::optional<double> expect_deg = std::nullopt,
                 const Rigid* start = nullptr, std::vector<DotMeas>* dots = nullptr);
int scan_pose(const Config& cfg, const CalibFile& calib, CaptureController& ctl, Servo* servo, const ScanArgs& a);
}  // namespace scanner
