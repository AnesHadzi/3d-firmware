#include <iostream>
#include <optional>
#include <string>
#include <CLI/CLI.hpp>
#include "cli/commands.hpp"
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

  SnapshotOptions snap;
  double exp_us = 0, gain = 0;
  std::string snap_out = snap.out.string();
  auto* snapshot = app.add_subcommand("snapshot", "One pair -> <out>/snapshot_cam{0,1}.png (8-bit, rotated) + stats");
  auto* o_exp = snapshot->add_option("--exp-us", exp_us, "Exposure in us (default from config)");
  auto* o_gain = snapshot->add_option("--gain", gain, "Analogue gain (default from config)");
  snapshot->add_flag("--laser", snap.laser, "Laser on");
  snapshot->add_flag("--led", snap.led, "LED on");
  snapshot->add_option("--out", snap_out, "Output directory")->capture_default_str();

  auto* session = app.add_subcommand("session", "Manage sessions");
  session->require_subcommand(1);
  std::string session_name;
  auto* session_new = session->add_subcommand("new", "Create and select a session");
  session_new->add_option("name", session_name, "Session name")->required();
  auto* session_list = session->add_subcommand("list", "List sessions (* = current)");

  auto* calib_pair = app.add_subcommand("calib-pair", "One calibration pair (laser off) into the current session");

  int step = -1, n = 0;
  auto* stop_set = app.add_subcommand("stop-set", "N laser-on, N laser-off, N LED pairs into the current session");
  stop_set->add_option("--step", step, "Stop number K")->required()->check(CLI::NonNegativeNumber);
  stop_set->add_option("--n", n, "Pairs per block (default: capture.frames_per_set)")->check(CLI::PositiveNumber);

  std::string session_dir;
  auto* calibrate = app.add_subcommand("calibrate", "Stereo calibration from the session's calib pairs -> calib.json");
  calibrate->add_option("session", session_dir, "Session directory")->required();
  auto* fit_plane = app.add_subcommand("fit-plane", "Laser plane from the session's stop-sets -> calib.json");
  fit_plane->add_option("session", session_dir, "Session directory")->required();
  int profile_step = -1;
  auto* profile = app.add_subcommand("profile", "Profiles per stop -> <session>/profiles/stepKKK.{ply,json}");
  profile->add_option("session", session_dir, "Session directory")->required();
  auto* o_pstep = profile->add_option("--step", profile_step, "Only this stop")->check(CLI::NonNegativeNumber);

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
    if (snapshot->parsed()) {
      if (o_exp->count()) snap.exp_us = exp_us;
      if (o_gain->count()) snap.gain = gain;
      snap.out = snap_out;
      return run_snapshot(cfg, snap);
    }
    if (session_new->parsed()) return run_session_new(cfg, session_name);
    if (session_list->parsed()) return run_session_list(cfg);
    if (calib_pair->parsed()) return run_calib_pair(cfg);
    if (stop_set->parsed()) return run_stop_set(cfg, step, n);
    if (calibrate->parsed()) return run_calibrate(cfg, session_dir);
    if (fit_plane->parsed()) return run_fit_plane(cfg, session_dir);
    if (profile->parsed())
      return run_profile(cfg, session_dir, o_pstep->count() ? std::optional<int>(profile_step) : std::nullopt);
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
