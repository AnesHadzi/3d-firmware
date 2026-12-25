#pragma once
// The work of `pose` and `scan-pose` on already-open cameras, so `scan` can run both without reopening them.
#include <filesystem>
#include "calib/calib_file.hpp"
#include "cli/commands.hpp"
#include "common/config.hpp"
namespace scanner {
class CaptureController;
class Servo;
struct ScanArgs {
  std::filesystem::path out_dir, pose_file;
  bool append = false;
  double seconds = 0, line_test_s = 0;   // seconds > 0: the scan ends by itself after that long
  size_t max_points = kDefaultMaxScanPoints;
};
// Where a measurement records its dots (test record, see turntable/dot_log.hpp).
struct DotLogTo { std::filesystem::path file; int run = 0; bool append = false; };
int measure_pose(const Config& cfg, const CalibFile& calib, CaptureController& ctl, const std::filesystem::path& out_json, bool hold,
                 const DotLogTo* log = nullptr);
int scan_pose(const Config& cfg, const CalibFile& calib, CaptureController& ctl, Servo* servo, const ScanArgs& a);
}  // namespace scanner
