#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <memory>
#include "calib/calib_file.hpp"
#include "profile/laser_axis.hpp"
#include "capture/capture_controller.hpp"
#include "capture/scan_loop.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "cli/pose_scan.hpp"
#include "cli/servo.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
#include "turntable/camera_drift.hpp"
#include "turntable/center_offset.hpp"
#include "turntable/machine.hpp"
#include "turntable/track_config.hpp"
#include "turntable/pose_measure.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
namespace {
constexpr double kSearchSeconds = 8;   // the whole-image search, before the search from the motor position
}
int run_scan(const Config& cfg, const std::filesystem::path& out_dir, const std::filesystem::path& pose_file) {
  using namespace std::chrono_literals;
  const auto t_begin = std::chrono::steady_clock::now();
  const std::filesystem::path cf = calib_file(cfg);
  if (!std::filesystem::exists(cf)) {
    std::cerr << "scanner: scan: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  LaserSheet sheet(cfg.profile.sheet_reject_mm);
  sheet.load(laser_axis_file(cfg), calib.created);
  if (!calib.turntable) {
    std::cerr << "scanner: scan: no turntable calibration (run turntable-calib)\n";
    return kExitNoCalib;
  }
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("move: motor board firmware updated\n");
  MotorBoard board(cfg.motor.device);
  board.command("PING", 2s);   // fail before the cameras open
  std::unique_ptr<Servo> servo;
  if (cfg.io.servo_sweep) {
    try { servo = std::make_unique<Servo>(cfg.io); }
    catch (const std::exception& e) { std::cerr << "warning: laser sweep off: " << e.what() << "\n"; }
  }
  const int stations = int(std::lround(360.0 / cfg.motor.step_deg));
  const double step = 360.0 / stations;
  const int turns = 1 + int(cfg.motor.scan_tilts_deg.size());   // level, then one per tilt angle
  int result = kExitFail;
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) {
    const Rigid axis_from_rig = calib.turntable->rig_from_axis.inverse();
    const cv::Vec2d offset = calib.turntable->center_offset_mm;
    // Every station is measured with the dots, all six values: the disc may turn, lean and shift any way. The motors only
    // say where to look. The calibrated axes say where to look when the arm has tilted, and whether something moved.
    const std::optional<Machine> machine = machine_from(*calib.turntable);
    const SolveParams solve = track_params_from(cfg.turntable).solve;
    if (!machine || (turns > 1 && !machine->tilt))
      std::printf("scan: WARNING the calibration has no %s: run the turntable calibration to have the pose checked against it\n",
                  machine ? "tilt axis" : "turntable axes");
    std::optional<Rigid> first;
    Rigid last;                 // the pose of the station before
    double theta_first = 0;     // station 1's turn: a full turn ends there again
    // A tilted turn: the axis as it then stands.
    Rigid turn_axis = axis_from_rig, turn_start;
    // Measures station k. start: where the disc should be (nullptr: search the whole image); theta: about its turn;
    // arm_deg: about the arm's angle.
    auto measure_station = [&](int k, const Rigid* start, double theta, double arm_deg) {
      const DotLogTo log{out_dir / "dots.csv", k + 1, k > 0};
      std::vector<DotMeas> dots;
      // First the search of the whole image: the larger index dots say which dot is which. Only if that fails, from where
      // the motors put the disc, which takes a disc 5 deg off (one dot) for one that is not.
      Config first_try = cfg;
      if (start) first_try.turntable.pose_timeout_s = std::min(cfg.turntable.pose_timeout_s, kSearchSeconds);
      const std::optional<double> expect = k > 0 ? std::optional<double>(theta) : std::nullopt;
      if (const int r = measure_pose(first_try, calib, ctl, pose_file, &log, expect, nullptr, &dots)) {
        if (!start) return r;
        if (const int again = measure_pose(cfg, calib, ctl, pose_file, &log, expect, start, &dots)) return again;
        std::printf("scan: WARNING station %d: dots found only from the motor position: the turn rests on the motor\n", k + 1);
      }
      const auto pose = read_pose_file(pose_file);
      if (!pose) return int(kExitFail);
      last = *pose;
      const AxisPose a = axis_pose(axis_from_rig, *pose);
      std::printf("station %d: turn %.3f deg, lean %.3f deg (x %.3f, y %.3f), shift %.3f %.3f %.3f mm\n", k + 1, a.theta_deg, a.tilt_deg,
                  a.tilt_x_deg, a.tilt_y_deg, a.shift_mm[0], a.shift_mm[1], a.shift_mm[2]);
      if (k > 0 && std::abs(std::remainder(a.theta_deg - theta, 360.0)) > 2)
        std::printf("scan: WARNING station %d: the disc is %.1f deg from where the motor should have turned it\n", k + 1,
                    std::remainder(a.theta_deg - theta, 360.0));
      if (machine && (k < stations || machine->tilt)) {
        const std::string w = machine_check(turn_cam1(calib.model, read_cam1_turn(pose_file)), calib.turntable->table, dots, *machine, a.theta_deg, arm_deg, *pose, solve);
        if (!w.empty()) std::printf("scan: WARNING station %d: %s\n", k + 1, w.c_str());
      }
      std::fflush(stdout);
      return int(kExitOk);
    };
    const std::filesystem::path turn_check = out_dir / "turn_check.json";
    // A turntable that moved since its calibration: stop before a scan that would come out wrong.
    auto moved_since_calibration = [&](const Rigid& pose) {
      const cv::Vec3d shift = axis_pose(axis_from_rig, pose).shift_mm;
      if (!disc_off_its_axis(offset, shift)) return false;
      std::cerr << "scanner: scan: the turntable has moved since its calibration (disc center " << std::lround(std::hypot(shift[0], shift[1]))
                << " mm from the axis, calibrated " << std::lround(cv::norm(offset)) << " mm): run the turntable calibration again\n";
      return true;
    };
    StationSteps s;
    s.pose = [&](int k) {
      const int i = k % stations;
      std::printf("station: %d/%d\n", k + 1, stations * turns);
      std::fflush(stdout);
      std::filesystem::create_directories(out_dir);
      const bool tilted = k >= stations;
      if (tilted && i == 0) return int(kExitOk);   // measured when the arm got there
      if (k > 0) {
        const double arm_deg = tilted ? cfg.motor.scan_tilts_deg[size_t(k / stations - 1)] : 0.0;
        const Rigid start = turned_pose(tilted ? turn_axis : axis_from_rig, last, -step);
        return measure_station(k, &start, theta_first - i * step, arm_deg);
      }
      if (const int r = measure_station(0, nullptr, 0, 0)) return r;
      first = last;
      theta_first = axis_pose(axis_from_rig, *first).theta_deg;
      if (moved_since_calibration(*first)) return int(kExitFail);
      // The tilted turns count from level, which the dots know: the step count is set right, or the scan stops.
      if (turns > 1) {
        const double off = axis_pose(axis_from_rig, *first).tilt_deg;
        if (off > 1) {
          std::cerr << "scanner: scan: the arm is not level (" << std::lround(off) << " deg): press Home, then scan\n";
          return int(kExitFail);
        }
        set_tilt_position(cfg, 0);
      }
      return int(kExitOk);
    };
    // The arm to the next angle and the dots there: where the disc is now says where the turn axis is now. The turntable
    // has made a full turn and stands as at station 1.
    s.tilt = [&](int turn) {
      const double angle = cfg.motor.scan_tilts_deg[size_t(turn - 1)];
      tilt_to(board, cfg, angle);
      std::optional<Rigid> start;
      if (machine && machine->tilt) start = machine_pose(*machine, theta_first, angle * machine->tilt->scale);
      if (const int r = measure_station(turn * stations, start ? &*start : nullptr, theta_first, angle * (start ? machine->tilt->scale : 1.0)))
        return r;
      const double got = tilt_between(*first, last), want = std::abs(angle);
      std::printf("tilt: the disc is %.1f deg from level (%.1f asked)\n", got, want);
      std::fflush(stdout);
      if (std::abs(got - want) > 3) {
        std::cerr << "scanner: scan: the arm did not tilt as asked (" << std::lround(got) << " deg instead of " << std::lround(want)
                  << "): check the tilt motor and motor.tilt_ratio\n";
        return int(kExitFail);
      }
      turn_start = last;
      turn_axis = tilted_axis(axis_from_rig, *first, last);
      return int(kExitOk);
    };
    // The arm may settle while the disc turns under it. Every station is measured, so this is only logged.
    s.turn_done = [&](int turn) {
      if (turn == 0) return;
      std::error_code ec;
      std::filesystem::remove(turn_check, ec);
      if (measure_pose(cfg, calib, ctl, turn_check, nullptr, theta_first) != kExitOk) return;
      if (const auto after = read_pose_file(turn_check)) {
        const PoseMove m = pose_move(turn_start, *after);
        std::printf("tilt: the disc moved %.2f deg, %.2f mm during the turn\n", m.deg, m.mm);
        std::fflush(stdout);
      }
    };
    s.scan = [&](int k) {
      ScanArgs a;
      a.out_dir = out_dir; a.pose_file = pose_file; a.append = k > 0; a.seconds = cfg.io.servo_sweep_period_s; a.sheet = &sheet;
      Config turn_cfg = cfg;
      if (k >= stations) turn_cfg.io.servo_scan_cycles = cfg.motor.tilt_scan_cycles;
      const int r = scan_pose(turn_cfg, calib, ctl, servo.get(), a);
      // How long the scan took so far, turns and dot pictures included. After every station, so a stopped scan has it too.
      if (r == kExitOk)
        std::ofstream(out_dir / kScanTimeFile) << "{\"seconds\": " << std::chrono::duration<double>(std::chrono::steady_clock::now() - t_begin).count() << "}\n";
      return r;
    };
    s.move = [&](int) {
      std::printf("move: turning %.1f deg\n", step);
      std::fflush(stdout);
      board.command(scan_move_command(step), 60s);
      return int(kExitOk);
    };
    // Every scan starts from the same position of the disc, whatever it was left at (a full turn ends there again).
    s.home = [&] {
      if (pose_file.empty() || cv::norm(calib.turntable->center_offset_mm) < kMinCenterOffsetMm) return int(kExitOk);   // no home to know
      std::printf("home: measuring where the disc stands\n");
      std::fflush(stdout);
      std::filesystem::create_directories(out_dir);
      if (const int r = measure_pose(cfg, calib, ctl, pose_file)) return r;
      const auto pose = read_pose_file(pose_file);
      if (!pose) return int(kExitFail);
      if (moved_since_calibration(*pose)) return int(kExitFail);
      const auto deg = home_move_deg(calib.turntable->center_offset_mm, axis_from_rig, axis_pose(axis_from_rig, *pose).theta_deg);
      if (deg && std::abs(*deg) >= 0.5) {
        std::printf("home: turning %.1f deg\n", *deg);
        std::fflush(stdout);
        board.command(scan_move_command(*deg), 60s);
      }
      return int(kExitOk);
    };
    result = scan_loop(stations, s, turns);
  }, [&] {
    try { board.send("STOP"); board.send("OFF"); } catch (...) {}   // held between stations, free afterwards
    if (servo) servo->finish(cfg.io.servo_center_deg);
  });
  return result;
}
}  // namespace scanner
