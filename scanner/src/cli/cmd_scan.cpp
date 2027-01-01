#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <functional>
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
#include "turntable/tilt_home.hpp"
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
  std::optional<LaserExposure> exposure;   // one for all stations
  if (!calib.turntable) {
    std::cerr << "scanner: scan: no turntable calibration (run turntable-calib)\n";
    return kExitNoCalib;
  }
  // Every station is measured with the dots, all six values: the disc may turn, lean and shift any way. The motors only
  // say where to look. The calibrated axes say where to look when the arm has tilted, and whether something moved.
  const std::optional<Machine> machine = machine_from(*calib.turntable);
  const bool knows_arm = machine && machine->tilt;
  const std::vector<double>& tilts = cfg.motor.scan_tilts_deg;
  if (!tilts.empty() && !knows_arm) {
    std::cerr << "scanner: scan: the tilt is not calibrated: run the turntable calibration (it covers all angles), or scan without tilt\n";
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
  const int turns = 1 + int(tilts.size());   // level, then one per tilt angle
  int result = kExitFail;
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) {
    const Rigid axis_from_rig = calib.turntable->rig_from_axis.inverse();
    const cv::Vec2d offset = calib.turntable->center_offset_mm;
    const SolveParams solve = track_params_from(cfg.turntable).solve;
    if (!machine)
      std::printf("scan: WARNING the calibration has no turntable axes: run the turntable calibration to have the pose checked against it\n");
    std::vector<std::string> notes;   // what was left out or came out different, told again at the end
    auto note = [&](const char* format, auto... v) {
      char b[160];
      std::snprintf(b, sizeof b, format, v...);
      notes.push_back(b);
      std::printf("scan: NOTE %s\n", b);
      std::fflush(stdout);
    };
    std::optional<Rigid> first;
    Rigid last;                 // the pose of the station before
    double theta_first = 0;     // station 1's turn: a full turn ends there again
    double arm_now = 0;         // the arm's angle, from the dots
    Rigid turn_axis = axis_from_rig, turn_start;   // the axis as it stands with the arm there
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
        note("position %d: the disc is %.1f deg from where the motor should have turned it", k + 1, std::remainder(a.theta_deg - theta, 360.0));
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
      const cv::Vec3d shift = axis_pose(axis_from_rig, knows_arm ? without_tilt(*machine, pose) : pose).shift_mm;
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
        const Rigid start = turned_pose(turn_axis, last, -step);
        return measure_station(k, &start, theta_first - i * step, arm_now);
      }
      if (const int r = measure_station(0, nullptr, 0, arm_now)) return r;
      first = last;
      theta_first = axis_pose(axis_from_rig, *first).theta_deg;
      if (moved_since_calibration(*first)) return int(kExitFail);
      return int(kExitOk);
    };
    // The arm to `target` and the dots there, corrected if it is off by more than `tolerance`. measure: the disc's pose.
    auto reach = [&](double target, double tolerance, const std::function<std::optional<Rigid>()>& measure) {
      return reach_tilt(target, arm_now, [&](double t) { tilt_to(board, cfg, t); },
                        [&]() -> std::optional<double> {
                          const auto pose = measure();
                          if (!pose) return std::nullopt;
                          const double a = arm_angle(*machine, *pose);
                          std::printf("tilt: the arm is at %.1f deg (%.1f asked)\n", a, target);
                          std::fflush(stdout);
                          return a;
                        },
                        [&](double a) { set_tilt_position(cfg, a); }, tolerance);
    };
    // The arm to the next angle: where the disc is now says where the turn axis is now. The turntable has made a full turn
    // and stands as at station 1. An angle that cannot be scanned does not spoil what is there: it is left out.
    s.tilt = [&](int turn) {
      using End = TiltReach::End;
      const double angle = tilts[size_t(turn - 1)], from = arm_now;
      std::printf("tilt: to %.1f deg\n", angle);
      std::fflush(stdout);
      const Rigid start = machine_pose(*machine, theta_first, angle);
      const TiltReach r = reach(angle, scan_tilt_tolerance(angle, cfg.motor.tilt_min_deg, cfg.motor.tilt_max_deg), [&]() -> std::optional<Rigid> {
        if (measure_station(turn * stations, &start, theta_first, angle)) return std::nullopt;
        return last;
      });
      if (r.end == End::NoDots) {
        note("%g deg left out: the dots are not visible there", angle);
        tilt_to(board, cfg, from);
        return kSkipTurn;
      }
      if (r.end == End::Blocked) {
        note("%g deg and the angles after it left out: the arm stopped at %.1f deg, something is in its way or the tilt motor slips", angle, r.angle_deg);
        tilt_to(board, cfg, from);
        return kEndScan;
      }
      if (r.end == End::Near) note("%g deg scanned at %.1f deg: the arm came no closer", angle, r.angle_deg);
      arm_now = r.angle_deg;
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
      a.out_dir = out_dir; a.pose_file = pose_file; a.append = k > 0; a.seconds = cfg.io.servo_sweep_period_s; a.sheet = &sheet; a.exposure = &exposure; a.notes = &notes;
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
      const bool knows_home = cv::norm(calib.turntable->center_offset_mm) >= kMinCenterOffsetMm;
      if (pose_file.empty() || (!knows_home && !knows_arm)) return int(kExitOk);
      std::printf("home: measuring where the disc stands\n");
      std::fflush(stdout);
      std::filesystem::create_directories(out_dir);
      auto measure = [&]() -> std::optional<Rigid> {
        return measure_pose(cfg, calib, ctl, pose_file) == kExitOk ? read_pose_file(pose_file) : std::nullopt;
      };
      std::optional<Rigid> pose = measure();
      if (!pose) return int(kExitFail);
      if (knows_arm) {
        arm_now = arm_angle(*machine, *pose);
        set_tilt_position(cfg, arm_now);   // whatever the count said, e.g. after the arm was moved by hand
        if (!tilts.empty()) {   // the dots then say where the arm really is: a stuck gear loses steps
          loosen_tilt(board, cfg);
          if (!(pose = measure())) return int(kExitFail);
          arm_now = arm_angle(*machine, *pose);
          set_tilt_position(cfg, arm_now);
        }
        // The first turn of a scan with tilt is the level one. Without tilt the arm stays where the user put it.
        if (!tilts.empty() && std::abs(arm_now) > 1) {
          std::printf("tilt: the arm starts at %.1f deg: to level first\n", arm_now);
          std::fflush(stdout);
          const TiltReach r = reach(0, 1, [&] { return pose = measure(); });
          if (r.end == TiltReach::End::NoDots || r.end == TiltReach::End::Blocked) {
            std::cerr << "scanner: scan: the arm does not come to level (it is at about " << std::lround(r.angle_deg) << " deg): something is in its way, or check the tilt motor\n";
            return int(kExitFail);
          }
          arm_now = r.angle_deg;
        }
        if (std::abs(arm_now) > 1) turn_axis = turn_axis_at(*machine, arm_now);
      }
      if (moved_since_calibration(*pose)) return int(kExitFail);
      if (!knows_home) return int(kExitOk);
      const auto deg = home_move_deg(calib.turntable->center_offset_mm, axis_from_rig, axis_pose(axis_from_rig, *pose).theta_deg);
      if (deg && std::abs(*deg) >= 0.5) {
        std::printf("home: turning %.1f deg\n", *deg);
        std::fflush(stdout);
        board.command(scan_move_command(*deg), 60s);
      }
      return int(kExitOk);
    };
    result = scan_loop(stations, s, turns);
    if (exposure) std::printf("scan: laser pictures: exposure %.1f ms, gain %.1f, chosen by the scanner\n", exposure->exposure_us / 1000, exposure->gain);
    for (const std::string& n : notes) std::printf("scan: NOTE %s\n", n.c_str());
  }, [&] {
    try { board.send("STOP"); board.send("OFF"); } catch (...) {}   // held between stations, free afterwards
    if (servo) servo->finish(cfg.io.servo_center_deg);
  });
  return result;
}
}  // namespace scanner
