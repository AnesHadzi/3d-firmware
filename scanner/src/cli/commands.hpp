#pragma once
#include <filesystem>
#include <optional>
#include <string>
#include "common/config.hpp"
namespace scanner {
// Exit codes. Errors print one line to stderr.
enum ExitCode : int {
  kExitOk = 0,
  kExitFail = 1,         // hardware / capture / I/O error, or a failed status check
  kExitUsage = 2,        // command line (CLI11)
  kExitConfig = 3,       // scanner.json missing or invalid
  kExitCalib = 4,        // calibration or plane fit failed (report still written)
  kExitNoCalib = 5,      // calib.json missing (or no laser plane where one is required)
};
struct SnapshotOptions {
  std::optional<double> exp_us, gain; bool laser = false, led = false;
  std::filesystem::path out = "/tmp/scanner";
};
// Hardware commands (need the cameras, PWM and GPIO).
int run_status(const Config& cfg, const std::filesystem::path& config_file);   // never throws
int run_snapshot(const Config& cfg, const SnapshotOptions& o);
int run_calib_pair(const Config& cfg);
int run_stop_set(const Config& cfg, int step, int n);
// Laser and LED GPIOs low, PWM channel disabled if exported. No cameras, no trigger_mode. 0 if all done, else 1.
int run_off(const Config& cfg);
// Offline commands (callable without hardware; used by the tests).
int run_session_new(const Config& cfg, const std::string& name);
int run_session_list(const Config& cfg);
int run_calibrate(const Config& cfg, const std::filesystem::path& session);
int run_fit_plane(const Config& cfg, const std::filesystem::path& session);
int run_profile(const Config& cfg, const std::filesystem::path& session, std::optional<int> step);
}  // namespace scanner
