#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "capture/scan_loop.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "cli/pose_scan.hpp"
#include "cli/servo.hpp"
#include "common/errors.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
#include "turntable/pose_measure.hpp"
namespace scanner {
int run_scan(const Config& cfg_in, const std::filesystem::path& out_dir, const std::filesystem::path& pose_file) {
  using namespace std::chrono_literals;
  Config cfg = cfg_in;
  const std::filesystem::path cf = calib_file(cfg);
  if (!std::filesystem::exists(cf)) {
    std::cerr << "scanner: scan: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  if (!calib.turntable) {
    std::cerr << "scanner: scan: no turntable calibration (run turntable-calib)\n";
    return kExitNoCalib;
  }
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("move: motor board firmware updated\n");
  MotorBoard board(cfg.motor.device);
  board.command("PING", 2s);   // fail before the cameras open
  std::unique_ptr<Servo> servo;
  if (cfg.io.servo_sweep) {
    try { servo = std::make_unique<Servo>(cfg.io); cfg.profile.swept_laser = true; }
    catch (const std::exception& e) { std::cerr << "warning: laser sweep off: " << e.what() << "\n"; }
  }
  const int stations = int(std::lround(360.0 / cfg.motor.step_deg));
  const double step = 360.0 / stations;
  int result = kExitFail;
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) {
    StationSteps s;
    s.pose = [&](int k) {
      std::printf("station: %d/%d\n", k + 1, stations);
      std::fflush(stdout);
      std::filesystem::create_directories(out_dir);
      const DotLogTo log{out_dir / "dots.csv", k + 1, k > 0};
      return measure_pose(cfg, calib, ctl, pose_file, false, &log);
    };
    s.scan = [&](int k) {
      ScanArgs a;
      a.out_dir = out_dir; a.pose_file = pose_file; a.append = k > 0; a.seconds = cfg.io.servo_sweep_period_s;
      return scan_pose(cfg, calib, ctl, servo.get(), a);
    };
    // Test: the pose once more after the sweep. The disc was not turned, so a difference means that it (or a camera)
    // moved during the sweep. One row per station in pose_check.csv; the points are not changed.
    s.check = [&](int k) {
      if (pose_file.empty()) return;
      const std::filesystem::path again = out_dir / "pose_check.json", csv = out_dir / "pose_check.csv";
      std::error_code ec;
      std::filesystem::copy_file(pose_file, again, std::filesystem::copy_options::overwrite_existing, ec);   // says which quarter turn
      std::printf("check: station %d/%d, measuring the pose again\n", k + 1, stations);
      std::fflush(stdout);
      const int r = measure_pose(cfg, calib, ctl, again, false);
      const auto before = read_pose_file(pose_file), after = read_pose_file(again);
      std::ofstream f(csv, k == 0 ? std::ios::trunc : std::ios::app);
      if (k == 0) f << "station,theta_deg,moved_deg,moved_mm,tilt_x_deg,tilt_y_deg,turn_deg,dx_mm,dy_mm,dz_mm\n";
      if (r != kExitOk || !before || !after) {
        std::printf("check: station %d/%d: not measured\n", k + 1, stations);
        return;
      }
      const Rigid axis_from_rig = calib.turntable->rig_from_axis.inverse();
      const PoseChange c = pose_change(axis_from_rig, *before, *after);
      f << k + 1 << ',' << axis_pose(axis_from_rig, *before).theta_deg << ',' << c.deg << ',' << c.mm << ',' << c.tilt_x_deg << ','
        << c.tilt_y_deg << ',' << c.turn_deg << ',' << c.dx_mm << ',' << c.dy_mm << ',' << c.dz_mm << '\n';
      std::printf("check: station %d/%d: moved during the sweep %.3f deg, %.3f mm\n", k + 1, stations, c.deg, c.mm);
      std::fflush(stdout);
    };
    s.move = [&](int) {
      std::printf("move: turning %.1f deg\n", step);
      std::fflush(stdout);
      board.command("MOVE " + std::to_string(step), 60s);
      return int(kExitOk);
    };
    // The last move left the disc one step past the last pose: measured once more, so that the saved position (which says
    // the quarter turn of the next scan) is where the disc stands. A failure only keeps the older position.
    s.finish = [&] {
      std::printf("finish: measuring where the disc stands\n");
      std::fflush(stdout);
      try {
        if (measure_pose(cfg, calib, ctl, pose_file, false) != kExitOk) std::printf("finish: warning: not measured\n");
      } catch (const std::exception& e) { std::printf("finish: warning: not measured: %s\n", e.what()); }
    };
    result = scan_loop(stations, s);
  }, [&] {
    try { board.send("STOP"); board.send("OFF"); } catch (...) {}   // held between stations, free afterwards
    if (servo) servo->finish(cfg.io.servo_center_deg);
  });
  return result;
}
}  // namespace scanner
