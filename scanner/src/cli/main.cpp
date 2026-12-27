#include <iostream>
#include <optional>
#include <string>
#include <CLI/CLI.hpp>
#include "cli/commands.hpp"
#include "cli/hw_lock.hpp"
#include "cli/signals.hpp"
#include "common/errors.hpp"
#include "common/version.hpp"
using namespace scanner;

int main(int argc, char** argv) {
  block_termination_signals();   // before libcamera starts its threads: they inherit the mask
  CLI::App app{"3D scanner control program"};
  app.set_version_flag("--version", SCANNER_VERSION);
  std::string config_path = "/etc/scanner/scanner.json";
  bool verbose = false;
  app.add_option("--config", config_path, "Path to scanner.json")->capture_default_str();
  app.add_flag("--verbose", verbose, "Verbose logging");
  app.require_subcommand(1);

  auto* status = app.add_subcommand("status", "Check cameras, trigger mode, PWM, GPIO, disk and calibration");

  auto* off = app.add_subcommand("off", "Laser and LED off, PWM disabled (after a crash); needs no cameras");

  std::string servo_arg;
  auto* servo = app.add_subcommand("servo", "Move the laser servo (GPIO12, 50 Hz PWM) to an angle, or switch it off");
  servo->add_option("angle", servo_arg, "Angle in degrees (0..io.servo_range_deg), or 'off' to stop the pulses")->required();

  SnapshotOptions snap;
  double exp_us = 0, gain = 0;
  std::string snap_out = snap.out.string();
  auto* snapshot = app.add_subcommand("snapshot", "One pair -> <out>/snapshot_cam{0,1}.png (8-bit) + stats");
  auto* o_exp = snapshot->add_option("--exp-us", exp_us, "Exposure in us (default from config)");
  auto* o_gain = snapshot->add_option("--gain", gain, "Analogue gain (default from config)");
  snapshot->add_flag("--laser", snap.laser, "Laser on");
  snapshot->add_flag("--led", snap.led, "LED on");
  snapshot->add_option("--out", snap_out, "Output directory")->capture_default_str();

  PreviewCmdOptions prev;
  double prev_exp = 0, prev_gain = 0;
  std::string prev_dir = prev.dir.string(), prev_save;
  auto* preview = app.add_subcommand("preview", "Live views for the web UI (runs until the page is closed)");
  auto* o_pexp = preview->add_option("--exp-us", prev_exp, "Exposure in us (default from config)");
  auto* o_pgain = preview->add_option("--gain", prev_gain, "Analogue gain (default from config)");
  preview->add_option("--dir", prev_dir, "Directory for the views and control.json (tmpfs)")->capture_default_str();
  preview->add_option("--save-dir", prev_save, "Directory for full-resolution saves (default: <sessions_dir>/../frames)");

  auto* session = app.add_subcommand("session", "Manage sessions");
  session->require_subcommand(1);
  std::string session_name;
  auto* session_new = session->add_subcommand("new", "Create and select a session");
  session_new->add_option("name", session_name, "Session name")->required();
  auto* session_list = session->add_subcommand("list", "List sessions (* = current)");
  auto* session_use = session->add_subcommand("use", "Select an existing session");
  session_use->add_option("name", session_name, "Session folder name (as shown by 'session list')")->required();

  auto* calib_pair = app.add_subcommand("calib-pair", "One calibration pair (laser off) into the current session");
  std::string capture_dir;
  auto* o_cp_session = calib_pair->add_option("--session", capture_dir, "Session directory (default: the current session)");

  int step = -1, n = 0;
  auto* stop_set = app.add_subcommand("stop-set", "N laser-on, N laser-off, N LED pairs into the current session");
  stop_set->add_option("--step", step, "Stop number K")->required()->check(CLI::NonNegativeNumber);
  stop_set->add_option("--n", n, "Pairs per block (default: capture.frames_per_set)")->check(CLI::PositiveNumber);
  auto* o_ss_session = stop_set->add_option("--session", capture_dir, "Session directory (default: the current session)");

  std::string session_dir;
  auto* calibrate = app.add_subcommand("calibrate", "Stereo calibration from the session's calib pairs -> calib.json");
  calibrate->add_option("session", session_dir, "Session directory")->required();
  auto* fit_plane = app.add_subcommand("fit-plane", "Laser plane from the session's stop-sets -> calib.json");
  fit_plane->add_option("session", session_dir, "Session directory")->required();
  int profile_step = -1;
  auto* profile = app.add_subcommand("profile", "Profiles per stop -> <session>/profiles/stepKKK.{ply,json}");
  profile->add_option("session", session_dir, "Session directory")->required();
  auto* o_pstep = profile->add_option("--step", profile_step, "Only this stop")->check(CLI::NonNegativeNumber);

  std::string scan_out = "/run/scanner/scan";
  auto* scan = app.add_subcommand("scan-pose", "Continuous scan until stopped (SIGTERM/Ctrl-C) -> <out>/scan.ply, scan.json");
  scan->add_option("--out", scan_out, "Output directory (use RAM)")->capture_default_str();
  size_t scan_max_points = kDefaultMaxScanPoints;
  scan->add_option("--max-points", scan_max_points, "The scan ends by itself at this many points (RAM limit)")->capture_default_str();
  double scan_line_test = 0;
  scan->add_option("--line-test", scan_line_test, "Line test: this many seconds on a flat target that does not move; no turntable, writes line_test.json (peak noise per row)")->check(CLI::NonNegativeNumber);
  bool scan_swept = false;
  scan->add_flag("--swept-laser", scan_swept, "The laser is moved by hand or a mechanism: no laser plane, two-camera points only, laser searched in the whole turntable volume (same as profile.swept_laser)");
  std::string scan_pose_file;
  scan->add_option("--pose", scan_pose_file, "The disc's fixed pose (from `scanner pose --out`): points go into the turntable's frame; without it they stay in the rig frame");
  bool scan_append = false;
  scan->add_flag("--append", scan_append, "Continue the scan in --out (scan.ply, poses.csv) instead of starting a new one");
  bool scan_bench = false;
  scan->add_flag("--bench", scan_bench, "Only grab and pair frames, print the rate (capture limit)");

  std::string full_out = "/run/scanner/scan", full_pose = "/run/scanner/scan/pose.json";
  auto* full = app.add_subcommand("scan", "Full scan: pose, scan-pose and move at every station of a turn (motor board on USB)");
  full->add_option("--out", full_out, "Output directory (use RAM)")->capture_default_str();
  full->add_option("--pose", full_pose, "Pose file, rewritten at every station")->capture_default_str();

  double move_deg = 0;
  auto* move_cmd = app.add_subcommand("move", "Turn the disc by this many degrees (motor board on USB)");
  move_cmd->add_option("deg", move_deg, "Relative angle in degrees")->required()->check(CLI::Range(-360.0, 360.0));

  double tilt_deg = 0, tilt_ratio = 0, tilt_speed = 0;
  auto* tilt_cmd = app.add_subcommand("tilt", "Tilt by this many degrees (second motor on the motor board); it keeps holding");
  auto* o_tilt_deg = tilt_cmd->add_option("deg", tilt_deg, "Relative angle in degrees")->check(CLI::Range(-90.0, 90.0));
  bool tilt_home = false;
  tilt_cmd->add_flag("--home", tilt_home, "Return to level (dots, counted steps if they are out of view)")->excludes(o_tilt_deg);
  auto* o_ratio = tilt_cmd->add_option("--ratio", tilt_ratio, "Gear ratio (default: motor.tilt_ratio)")->check(CLI::Range(1.0, 200.0));

  auto* o_speed = tilt_cmd->add_option("--speed", tilt_speed, "deg/s (default: motor.tilt_deg_per_s)")->check(CLI::Range(1.0, 90.0));

  auto* pose_cmd = app.add_subcommand("pose", "Pose of the disc standing still (laser off): waits until it is still, prints turn, tilt and shift");
  std::string pose_out;
  pose_cmd->add_option("--out", pose_out, "Also write the pose to this JSON file (ok = the disc stands still)");
  bool pose_hold = false;
  pose_cmd->add_flag("--hold", pose_hold, "Keep measuring after the disc is still, until stopped: the file follows the disc");

  auto* tt_calib = app.add_subcommand("turntable-calib", "Turntable dot table and axis from one hand-turned revolution of the empty disc -> calib.json");

  ServeOptions serve_opt;
  std::string web_root = serve_opt.web_root.string(), three_root = serve_opt.three_root.string();
  auto* serve = app.add_subcommand("serve", "Web UI: HTTP server on the given port (hardware actions run this CLI)");
  serve->add_option("--port", serve_opt.port, "TCP port")->capture_default_str()->check(CLI::Range(1, 65535));
  serve->add_option("--bind", serve_opt.bind, "Address to listen on")->capture_default_str();
  serve->add_option("--web-root", web_root, "Directory with the web UI files")->capture_default_str();
  serve->add_option("--three-root", three_root, "three.js directory (served at /three)")->capture_default_str();
  serve->add_option("--cli", serve_opt.cli, "Program run for hardware actions (tests)")->group("");

  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError& e) {
    const int r = app.exit(e);   // prints help / version / the error
    return r == 0 ? kExitOk : kExitUsage;
  }
  (void)verbose;

  Config cfg;
  try {
    cfg = load_config(config_path);
  } catch (const std::exception& e) {
    std::cerr << "scanner: config error: " << e.what() << "\n";
    return kExitConfig;
  }
  try {
    if (status->parsed()) return run_status(cfg, config_path);
    if (off->parsed()) return run_off(cfg);
    if (servo->parsed()) {
      if (servo_arg == "off") return run_servo(cfg, true, 0);
      double angle = 0;
      try {
        size_t used = 0;
        angle = std::stod(servo_arg, &used);
        if (used != servo_arg.size()) throw std::invalid_argument("");
      } catch (const std::exception&) {
        std::cerr << "scanner: servo: '" << servo_arg << "' is not an angle in degrees or 'off'\n";
        return kExitUsage;
      }
      return run_servo(cfg, false, angle);
    }
    if (snapshot->parsed()) {
      if (o_exp->count()) snap.exp_us = exp_us;
      if (o_gain->count()) snap.gain = gain;
      snap.out = snap_out;
      return run_snapshot(cfg, snap);
    }
    if (preview->parsed()) {
      if (o_pexp->count()) prev.exp_us = prev_exp;
      if (o_pgain->count()) prev.gain = prev_gain;
      prev.dir = prev_dir;
      prev.save_dir = prev_save;
      return run_preview_cmd(cfg, prev);
    }
    if (session_new->parsed()) return run_session_new(cfg, session_name);
    if (session_list->parsed()) return run_session_list(cfg);
    if (session_use->parsed()) return run_session_use(cfg, session_name);
    if (serve->parsed()) {
      serve_opt.config_path = config_path;
      serve_opt.web_root = web_root;
      serve_opt.three_root = three_root;
      return run_serve(cfg, serve_opt);
    }
    if (calib_pair->parsed())
      return run_calib_pair(cfg, o_cp_session->count() ? std::optional<std::filesystem::path>(capture_dir) : std::nullopt);
    if (stop_set->parsed())
      return run_stop_set(cfg, step, n,
                          o_ss_session->count() ? std::optional<std::filesystem::path>(capture_dir) : std::nullopt);
    if (calibrate->parsed()) return run_calibrate(cfg, session_dir);
    if (fit_plane->parsed()) return run_fit_plane(cfg, session_dir);
    if (tt_calib->parsed()) return run_turntable_calib(cfg);
    if (pose_cmd->parsed()) return run_pose(cfg, pose_out, pose_hold);
    if (scan->parsed()) { if (scan_swept) cfg.profile.swept_laser = true; return run_scan_pose(cfg, scan_out, scan_bench, scan_max_points, scan_line_test, scan_pose_file, scan_append); }
    if (full->parsed()) return run_scan(cfg, full_out, full_pose);
    if (move_cmd->parsed()) return run_move(cfg, move_deg);
    if (tilt_cmd->parsed() && tilt_home) return run_tilt_home(cfg);
    if (tilt_cmd->parsed() && !o_tilt_deg->count()) { std::cerr << "scanner: tilt: give an angle or --home\n"; return kExitUsage; }
    if (tilt_cmd->parsed()) return run_tilt(cfg, tilt_deg, o_ratio->count() ? tilt_ratio : cfg.motor.tilt_ratio,
                                           o_speed->count() ? tilt_speed : cfg.motor.tilt_deg_per_s);
    if (profile->parsed())
      return run_profile(cfg, session_dir, o_pstep->count() ? std::optional<int>(profile_step) : std::nullopt);
  } catch (const HwBusyError& e) {
    std::cerr << "scanner: " << e.what() << "\n";
    return kExitFail;
  } catch (const ConfigError& e) {
    std::cerr << "scanner: config error: " << e.what() << "\n";
    return kExitConfig;
  } catch (const CalibError& e) {
    std::cerr << "scanner: calibration error: " << e.what() << "\n";
    return kExitCalib;
  } catch (const std::exception& e) {
    std::cerr << "scanner: error: " << e.what() << "\n";
    return kExitFail;
  }
  return kExitUsage;
}
