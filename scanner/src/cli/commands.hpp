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
struct PreviewCmdOptions {
  std::optional<double> exp_us, gain;
  std::filesystem::path dir = "/dev/shm/scanner-preview";
  std::filesystem::path save_dir;   // empty: <sessions_dir>/../frames
};
struct ServeOptions {
  std::filesystem::path config_path = "/etc/scanner/scanner.json";
  std::string bind = "0.0.0.0"; int port = 80;
  std::filesystem::path web_root = "/usr/share/scanner/web", three_root = "/usr/share/javascript/three";
  std::string cli = "/proc/self/exe";
};
// Web UI server (never touches the hardware itself; runs this program as a child for every hardware action).
int run_serve(const Config& cfg, const ServeOptions& o);
// Hardware commands (need the cameras, PWM and GPIO).
int run_status(const Config& cfg, const std::filesystem::path& config_file);   // never throws
int run_snapshot(const Config& cfg, const SnapshotOptions& o);
// Live preview for the web UI until the page goes away (see capture/preview.hpp). Laser and LED stay off.
int run_preview_cmd(const Config& cfg, const PreviewCmdOptions& o);
// session: capture into this session directory instead of the current one.
int run_calib_pair(const Config& cfg, const std::optional<std::filesystem::path>& session = std::nullopt);
int run_stop_set(const Config& cfg, int step, int n, const std::optional<std::filesystem::path>& session = std::nullopt);
// Laser and LED GPIOs low, PWM channel disabled if exported. No cameras, no trigger_mode. 0 if all done, else 1.
int run_off(const Config& cfg);
// Offline commands (callable without hardware; used by the tests).
int run_session_new(const Config& cfg, const std::string& name);
int run_session_list(const Config& cfg);
int run_session_use(const Config& cfg, const std::string& name);   // name = folder under sessions_dir
int run_calibrate(const Config& cfg, const std::filesystem::path& session);
int run_fit_plane(const Config& cfg, const std::filesystem::path& session);
int run_profile(const Config& cfg, const std::filesystem::path& session, std::optional<int> step);
}  // namespace scanner
