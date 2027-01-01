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
  kExitCalib = 4,        // calibration failed (report still written)
  kExitNoCalib = 5,      // no camera calibration, or no turntable calibration where one is needed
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
  std::string config_error;   // the settings file could not be read: the page says so
};
// The mesh of a saved scan (scan.ply and poses.csv in `scan`), with calib.json as it is now -> one file for the web page (web/device_mesh.js). size: of the triangles, mm, 0 = the usual.
struct MeshCmdOptions { std::filesystem::path scan = "/run/scanner/scan", out; double cut = 1.5, size = 0; bool reflections = true, align = false, poisson = false; int threads = 4; };
inline constexpr const char* kMeshMagic = "SCMESH1\n";
int run_mesh(const Config& cfg, const MeshCmdOptions& o);
// Web UI server (never touches the hardware itself; runs this program as a child for every hardware action).
int run_serve(const Config& cfg, const ServeOptions& o);
// Hardware commands (need the cameras, PWM and GPIO).
int run_status(const Config& cfg, const std::filesystem::path& config_file);   // never throws
int run_snapshot(const Config& cfg, const SnapshotOptions& o);
// Live preview for the web UI until the page goes away (see capture/preview.hpp). Laser and LED stay off.
int run_preview_cmd(const Config& cfg, const PreviewCmdOptions& o);
// One picture pair of the calibration board into this folder (made if it is not there).
int run_calib_pair(const Config& cfg, const std::filesystem::path& session);
// Continuous scan: streams stereo pairs, triangulates each (rig frame, no filtering) and appends the points to
// <out_dir>/scan.ply (+ scan.json stats) until SIGTERM/SIGINT (Stop). out_dir is RAM (/run/scanner), never the SD card.
// Laser/LED are not controlled.
inline constexpr size_t kDefaultMaxScanPoints = 16'000'000;   // 512 MB of RAM in scan.ply; the scan then ends by itself
int run_scan_pose(const Config& cfg, const std::filesystem::path& out_dir, bool bench = false, size_t max_points = kDefaultMaxScanPoints, double line_test_s = 0, const std::filesystem::path& pose_file = {});   // line_test_s > 0: line test of that many seconds (no turntable, laser peak noise written to line_test.json)   // bench: grab and pair only, print fps
// pose_file: the disc's fixed pose (`scanner pose --out`): points go into the turntable frame, none = rig frame.
// One hand-turned revolution of the empty turntable -> dot table and axis in calib.json (laser off, calib exposure).
int run_turntable_calib(const Config& cfg);
// The pose of the disc standing still (laser off, turntable exposure and gain): waits until the disc stops moving, prints the median
// of the last frames (turn, tilt, shift) and writes it to out_json if given. Fails if the dots are not found or the disc keeps moving.
int run_pose(const Config& cfg, const std::filesystem::path& out_json = {});
// Are the cameras and the turntable still calibrated (calib/calib_checks.hpp)? Needs no board, changes nothing. Arm level, laser off.
int run_check_calib(const Config& cfg);
// Laser and LED GPIOs low, PWM channel disabled if exported. No cameras, no trigger_mode. 0 if all done, else 1.
int run_off(const Config& cfg);
// Turns the disc by deg (motor board on USB; its firmware is updated first if needed).
int run_move(const Config& cfg, double deg);
// Tilts by deg through a ratio:1 gearbox (second motor on the board); the motor is off afterwards.
int run_tilt(const Config& cfg, double deg, double ratio, double deg_per_s);
// Back to level (the dots, and the counted steps if they are out of view).
int run_tilt_home(const Config& cfg);
class MotorBoard;
// Tilts to `target_deg` by the count, arriving from the same side each time.
void tilt_to(MotorBoard& board, const Config& cfg, double target_deg);
// The tilt gear can stick after a rest: swings the arm fast 15 deg both ways and back to where it was, inside the
// safe range. A stuck gear can lose steps in this: check the arm with the dots afterwards.
void loosen_tilt(MotorBoard& board, const Config& cfg);
std::vector<double> tilt_loosen_angles(double at_deg, double min_deg, double max_deg);   // the angles of that swing
double tilt_sync(MotorBoard& board, const Config& cfg);   // adds what the board moved since last asked, returns tilt_position
double tilt_position(const Config& cfg);   // degrees from home by the counted steps
void set_tilt_position(const Config& cfg, double deg);   // the arm is known to be there (0 = level)
// The full scan (the web UI's Scan): pose, scan-pose and move at every station of a turn; the cameras open once.
int run_scan(const Config& cfg, const std::filesystem::path& out_dir, const std::filesystem::path& pose_file);
// Servo (laser sweep) on hardware PWM: angle in degrees (0..servo_range_deg), or off = stop the pulses (servo goes limp).
// The pulses keep running after the command exits, so the servo holds its position.
int run_servo(const Config& cfg, bool off, double angle_deg);
// Offline commands (callable without hardware; used by the tests).
int run_calibrate(const Config& cfg, const std::filesystem::path& session);
}  // namespace scanner
