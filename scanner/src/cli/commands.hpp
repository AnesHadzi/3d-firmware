#pragma once
#include "io/servo.hpp"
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
  std::filesystem::path dir = "/run/scanner/preview";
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
// Continuous scan: streams stereo pairs, triangulates each (rig frame, no filtering) and appends the points to
// <out_dir>/scan.ply (+ scan.json stats) until SIGTERM/SIGINT (Stop). out_dir is RAM (/run/scanner), never the SD card.
// Laser/LED are not controlled.
inline constexpr size_t kDefaultMaxScanPoints = 16'000'000;   // 512 MB of RAM in scan.ply; the scan then ends by itself
int run_scan_pose(const Config& cfg, const std::filesystem::path& out_dir, bool bench = false, size_t max_points = kDefaultMaxScanPoints, double line_test_s = 0, const std::filesystem::path& pose_file = {}, bool append = false);   // line_test_s > 0: line test of that many seconds (no turntable, laser peak noise written to line_test.json)   // bench: grab and pair only, print fps
// pose_file: the disc's fixed pose (`scanner pose --out`): points go into the turntable frame, none = rig frame. append: continue the scan in out_dir (scan.ply, poses.csv) instead of starting a new one.
// One hand-turned revolution of the empty turntable -> dot table and axis in calib.json (laser off, calib exposure).
int run_turntable_calib(const Config& cfg);
// The pose of the disc standing still (laser off, turntable exposure and gain): waits until the disc stops moving, prints the median
// of the last frames (turn, tilt, shift) and writes it to out_json if given. Fails if the dots are not found or the disc keeps moving.
int run_pose(const Config& cfg, const std::filesystem::path& out_json = {}, bool hold = false);   // hold: keeps measuring after the disc is still (the file follows the disc) until stopped
// Laser and LED GPIOs low, PWM channel disabled if exported. No cameras, no trigger_mode. 0 if all done, else 1.
int run_off(const Config& cfg);
// Turns the disc by deg (motor board on USB; its firmware is updated first if needed).
int run_move(const Config& cfg, double deg);
// Tilts by deg through a ratio:1 gearbox (second motor on the board); the motor keeps holding afterwards.
int run_tilt(const Config& cfg, double deg, double ratio, double deg_per_s);
// Back to level (the dots, and the counted steps if they are out of view).
int run_tilt_home(const Config& cfg);
class MotorBoard;
// Tilts to `target_deg` by the count, arriving from the same side each time.
void tilt_to(MotorBoard& board, const Config& cfg, double target_deg);
double tilt_sync(MotorBoard& board, const Config& cfg);   // adds what the board moved since last asked, returns tilt_position
double tilt_position(const Config& cfg);   // degrees from home by the counted steps
void set_tilt_position(const Config& cfg, double deg);   // the arm is known to be there (0 = level)
// The full scan (the web UI's Scan): pose, scan-pose and move at every station of a turn; the cameras open once.
int run_scan(const Config& cfg, const std::filesystem::path& out_dir, const std::filesystem::path& pose_file);
// Servo (laser sweep) on hardware PWM: angle in degrees (0..servo_range_deg), or off = stop the pulses (servo goes limp).
// The pulses keep running after the command exits, so the servo holds its position.
int run_servo(const Config& cfg, bool off, double angle_deg);
// Offline commands (callable without hardware; used by the tests).
int run_session_new(const Config& cfg, const std::string& name);
int run_session_list(const Config& cfg);
int run_session_use(const Config& cfg, const std::string& name);   // name = folder under sessions_dir
int run_calibrate(const Config& cfg, const std::filesystem::path& session);
int run_fit_plane(const Config& cfg, const std::filesystem::path& session);
int run_profile(const Config& cfg, const std::filesystem::path& session, std::optional<int> step);
}  // namespace scanner
