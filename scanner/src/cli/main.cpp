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
  app.add_option("--config", config_path, "Path to scanner.json")->capture_default_str();
  app.require_subcommand(1);

  auto* status = app.add_subcommand("status", "Check cameras, trigger mode, PWM, GPIO, disk and calibration");

  auto* off = app.add_subcommand("off", "Laser and LED off, PWM disabled (after a crash); needs no cameras");

  std::string servo_arg;
  auto* servo = app.add_subcommand("servo", "Move the laser servo (GPIO12) to an angle, or switch it off");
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

  std::string calib_dir;
  auto* calib_pair = app.add_subcommand("calib-pair", "One picture pair of the calibration board (laser off)");
  calib_pair->add_option("--session", calib_dir, "Folder for the pairs of this calibration, made if it is not there")->required();

  std::string session_dir;
  auto* calibrate = app.add_subcommand("calibrate", "Camera calibration from the pairs in a folder -> calib.json");
  calibrate->add_option("session", session_dir, "The folder given to calib-pair")->required();

  std::string scan_out = "/run/scanner/scan";
  auto* scan = app.add_subcommand("scan-pose", "Continuous scan until stopped (SIGTERM/Ctrl-C) -> <out>/scan.ply, scan.json");
  scan->add_option("--out", scan_out, "Output directory (use RAM)")->capture_default_str();
  size_t scan_max_points = kDefaultMaxScanPoints;
  scan->add_option("--max-points", scan_max_points, "The scan ends by itself at this many points (RAM limit)")->capture_default_str();
  double scan_line_test = 0;
  scan->add_option("--line-test", scan_line_test, "Line test: this many seconds on a flat target that does not move; no turntable, writes line_test.json (peak noise per row)")->check(CLI::NonNegativeNumber);
  std::string scan_pose_file;
  scan->add_option("--pose", scan_pose_file, "The disc's fixed pose (from `scanner pose --out`): points go into the turntable's frame; without it they stay in the rig frame");
  bool scan_bench = false;
  scan->add_flag("--bench", scan_bench, "Only grab and pair frames, print the rate (capture limit)");

  std::string full_out = "/run/scanner/scan", full_pose = "/run/scanner/scan/pose.json";
  auto* full = app.add_subcommand("scan", "Full scan: pose, scan-pose and move at every station of a turn (motor board on USB)");
  full->add_option("--out", full_out, "Output directory (use RAM)")->capture_default_str();
  full->add_option("--pose", full_pose, "Pose file, rewritten at every station")->capture_default_str();

  std::vector<double> full_tilts;
  auto* o_tilts = full->add_option("--tilts", full_tilts, "Also a full turn at each of these tilt angles, e.g. 20,-15 (default: motor.scan_tilts_deg; 0: level only)")->delimiter(',');

  bool save_lines = false;
  for (CLI::App* c : {full, scan})
    c->add_flag("--save-lines", save_lines, "Also keep the pixels around the laser line of every picture (laser_lines/), for tests on a computer; default: capture.save_lines");

  double move_deg = 0;
  auto* move_cmd = app.add_subcommand("move", "Turn the disc by this many degrees (motor board on USB)");
  move_cmd->add_option("deg", move_deg, "Relative angle in degrees")->required()->check(CLI::Range(-360.0, 360.0));

  double tilt_deg = 0, tilt_ratio = 0, tilt_speed = 0;
  auto* tilt_cmd = app.add_subcommand("tilt", "Tilt by this many degrees (second motor on the motor board); the motor is off afterwards");
  auto* o_tilt_deg = tilt_cmd->add_option("deg", tilt_deg, "Relative angle in degrees")->check(CLI::Range(-90.0, 90.0));
  bool tilt_home = false;
  tilt_cmd->add_flag("--home", tilt_home, "Return to level (dots, counted steps if they are out of view)")->excludes(o_tilt_deg);
  auto* o_ratio = tilt_cmd->add_option("--ratio", tilt_ratio, "Gear ratio (default: motor.tilt_ratio)")->check(CLI::Range(1.0, 200.0));

  auto* o_speed = tilt_cmd->add_option("--speed", tilt_speed, "deg/s (default: motor.tilt_deg_per_s)")->check(CLI::Range(1.0, 90.0));

  auto* pose_cmd = app.add_subcommand("pose", "Pose of the disc standing still (laser off): waits until it is still, prints turn, tilt and shift");
  std::string pose_out;
  pose_cmd->add_option("--out", pose_out, "Also write the pose to this JSON file (ok = the disc stands still)");

  auto* check_calib = app.add_subcommand("check-calib", "Are the cameras and the turntable still calibrated? The calibration's own board pictures and the dots of the level disc (laser off); changes nothing");

  auto* tt_calib = app.add_subcommand("turntable-calib", "Turntable dot table and axis from one hand-turned revolution of the empty disc -> calib.json");

  std::string mesh_scan = "/run/scanner/scan", mesh_out;
  MeshCmdOptions mesh_opt;
  bool mesh_all = false;
  auto* mesh_cmd = app.add_subcommand("mesh", "Mesh of a scan (scan.ply, poses.csv) -> a file for the web page; needs no cameras");
  mesh_cmd->add_option("--scan", mesh_scan, "Scan directory")->capture_default_str();
  mesh_cmd->add_option("--out", mesh_out, "File to write")->required();
  mesh_cmd->add_option("--cut", mesh_opt.cut, "Points lower than this (mm) are the disc")->capture_default_str()->check(CLI::Range(0.0, 100.0));
  mesh_cmd->add_option("--size", mesh_opt.size, "Size of the triangles (mm), 0.1 to 0.4; without it 0.2, with --poisson 0.27")->check(CLI::Range(0.1, 0.4));
  mesh_cmd->add_flag("--align", mesh_opt.align, "Fit the stations to each other by the shape of the object first (ICP)");
  mesh_cmd->add_flag("--poisson", mesh_opt.poisson, "One closed, smooth surface through all points (screened Poisson), cut back to where points are");
  mesh_cmd->add_flag("--keep-reflections", mesh_all, "Do not look for reflections");
  mesh_cmd->add_option("--threads", mesh_opt.threads, "Processor cores to use")->capture_default_str()->check(CLI::Range(1, 64));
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

  Config cfg;
  try {
    if (serve->parsed()) {   // the page must come up in any case: an update that fixes the file comes through it
      cfg = load_config_or_defaults(config_path, serve_opt.config_error);
      if (!serve_opt.config_error.empty()) std::cerr << "scanner: config error: " << serve_opt.config_error << " (serving the page with default settings)\n";
    } else cfg = load_config(config_path);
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
    if (serve->parsed()) {
      serve_opt.config_path = config_path;
      serve_opt.web_root = web_root;
      serve_opt.three_root = three_root;
      return run_serve(cfg, serve_opt);
    }
    if (calib_pair->parsed()) return run_calib_pair(cfg, calib_dir);
    if (calibrate->parsed()) return run_calibrate(cfg, session_dir);
    if (tt_calib->parsed()) return run_turntable_calib(cfg);
    if (pose_cmd->parsed()) return run_pose(cfg, pose_out);
    if (check_calib->parsed()) return run_check_calib(cfg);
    if (save_lines) cfg.capture.save_lines = true;
    if (scan->parsed()) return run_scan_pose(cfg, scan_out, scan_bench, scan_max_points, scan_line_test, scan_pose_file);
    if (mesh_cmd->parsed()) { mesh_opt.scan = mesh_scan; mesh_opt.out = mesh_out; mesh_opt.reflections = !mesh_all; return run_mesh(cfg, mesh_opt); }
    if (full->parsed()) {
      Config scan_cfg = cfg;
      if (o_tilts->count()) {
        std::erase(full_tilts, 0.0);
        scan_cfg.motor.scan_tilts_deg = full_tilts;
        if (const std::string e = scan_tilts_error(scan_cfg.motor); !e.empty()) { std::cerr << "scanner: scan: " << e << "\n"; return kExitUsage; }
      }
      return run_scan(scan_cfg, full_out, full_pose);
    }
    if (move_cmd->parsed()) return run_move(cfg, move_deg);
    if (tilt_cmd->parsed() && tilt_home) return run_tilt_home(cfg);
    if (tilt_cmd->parsed() && !o_tilt_deg->count()) { std::cerr << "scanner: tilt: give an angle or --home\n"; return kExitUsage; }
    if (tilt_cmd->parsed()) return run_tilt(cfg, tilt_deg, o_ratio->count() ? tilt_ratio : cfg.motor.tilt_ratio,
                                           o_speed->count() ? tilt_speed : cfg.motor.tilt_deg_per_s);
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
