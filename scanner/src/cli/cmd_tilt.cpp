#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <nlohmann/json.hpp>
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "cli/pose_scan.hpp"
#include "cli/signals.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
#include "turntable/machine.hpp"
#include "turntable/pose_measure.hpp"
#include "turntable/tilt_home.hpp"
namespace scanner {
namespace {
std::filesystem::path position_file(const Config& cfg) { return std::filesystem::path(cfg.capture.calib_dir) / "tilt_position.json"; }

// The board counts what the arm really moved since it was last asked, also in a move that was stopped.
void add_counted(MotorBoard& board, const Config& cfg) {
  const double moved = std::stod(board.command("TILTED", std::chrono::seconds(2)));
  if (moved != 0) set_tilt_position(cfg, tilt_position(cfg) + moved);
}

void move_tilt(MotorBoard& board, const Config& cfg, double deg, double ratio, double deg_per_s) {
  std::printf("tilt: moving %.2f deg at %g deg/s (gear %g:1)\n", deg, deg_per_s, ratio);
  std::fflush(stdout);
  add_counted(board, cfg);   // what a stopped move left uncounted
  board.command("TILT " + std::to_string(deg) + " " + std::to_string(ratio) + " " + std::to_string(deg_per_s),
                std::chrono::seconds(long(std::abs(deg) / deg_per_s) + 30));
  add_counted(board, cfg);
}

// Nothing holds the arm once the command is over: a motor that holds is heard and gets warm. An arm that is not balanced sinks.
class ReleaseTilt {
 public:
  explicit ReleaseTilt(MotorBoard& b) : board_(b) {}
  ~ReleaseTilt() { try { board_.command("OFF TILT", std::chrono::seconds(2)); } catch (...) {} }
  ReleaseTilt(const ReleaseTilt&) = delete;
  ReleaseTilt& operator=(const ReleaseTilt&) = delete;
 private:
  MotorBoard& board_;
};
}  // namespace

double tilt_position(const Config& cfg) {
  std::ifstream in(position_file(cfg));
  if (!in) return 0;
  const nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
  return j.is_object() ? j.value("deg", 0.0) : 0.0;
}

void tilt_to(MotorBoard& board, const Config& cfg, double target_deg) {
  constexpr double kApproach = 3;   // more than the gear's play
  add_counted(board, cfg);
  const double d = target_deg - tilt_position(cfg);
  if (std::abs(d) < 0.05) return;
  auto move = [&](double deg) { move_tilt(board, cfg, deg, cfg.motor.tilt_ratio, cfg.motor.tilt_deg_per_s); };
  // Up: one move without a stop, a stop is one more start for a gear that sticks. Down: past the angle, then up to it.
  const double back = std::min(kApproach, target_deg - cfg.motor.tilt_min_deg);   // not out of the safe range
  if (d >= back || back < 0.05) return move(d);
  move(d - back);
  move(back);
}

std::vector<double> tilt_loosen_angles(double at_deg, double min_deg, double max_deg) {
  constexpr double kSwing = 15;   // small moves do not free it
  if (at_deg < min_deg || at_deg > max_deg || max_deg - min_deg < 1) return {};
  const double up = std::min(at_deg + kSwing, max_deg), down = std::max(at_deg - kSwing, min_deg);
  return {up, down, up, down, at_deg};
}

void loosen_tilt(MotorBoard& board, const Config& cfg) {
  constexpr double kDegPerS = 30;   // fast: slow moves stick
  const std::vector<double> angles = tilt_loosen_angles(tilt_sync(board, cfg), cfg.motor.tilt_min_deg, cfg.motor.tilt_max_deg);
  if (angles.empty()) return;
  std::printf("tilt: loosening the gear: %.0f to %.0f deg, twice\n", angles[1], angles[0]);
  std::fflush(stdout);
  for (double a : angles)
    if (const double d = a - tilt_position(cfg); std::abs(d) >= 0.05)
      move_tilt(board, cfg, d, cfg.motor.tilt_ratio, std::max(kDegPerS, cfg.motor.tilt_deg_per_s));
}

double tilt_sync(MotorBoard& board, const Config& cfg) {
  add_counted(board, cfg);
  return tilt_position(cfg);
}

void set_tilt_position(const Config& cfg, double deg) {
  std::ofstream f(position_file(cfg));
  f << nlohmann::json{{"deg", deg}}.dump() << "\n";
  if (!f) std::fprintf(stderr, "tilt: warning: cannot write %s\n", position_file(cfg).c_str());
}

// Tilts by deg and waits. The motor is off afterwards, also after Stop.
int run_tilt(const Config& cfg, double deg, double ratio, double deg_per_s) {
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("tilt: motor board firmware updated\n");
  MotorBoard board(cfg.motor.device);
  SignalCleanupScope stop([&] { board.send("STOP"); board.send("OFF TILT"); });
  add_counted(board, cfg);
  const double at = tilt_position(cfg), to = at + deg;
  if ((deg > 0 && to > cfg.motor.tilt_max_deg + 0.01) || (deg < 0 && to < cfg.motor.tilt_min_deg - 0.01)) {
    std::fprintf(stderr, "scanner: tilt: the arm is at %.1f deg and must stay within %g to %g deg (motor.tilt_min_deg, tilt_max_deg); if it is not there, press Home\n",
                 at, cfg.motor.tilt_min_deg, cfg.motor.tilt_max_deg);
    return kExitFail;
  }
  const ReleaseTilt release(board);
  move_tilt(board, cfg, deg, ratio, deg_per_s);
  return kExitOk;
}

namespace {
// With the tilt axis known the dots give the arm's angle with its sign: straight back, no trial moves.
int home_calibrated(const Config& cfg, const CalibFile& calib, const Machine& m, MotorBoard& board) {
  const std::filesystem::path pose_file = "/run/scanner/home_pose.json";
  constexpr double kLevel = 0.3;
  TiltReach r;
  CaptureConfig cap = cfg.capture;
  cap.gain = cfg.turntable.gain;
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {
    auto angle = [&]() -> std::optional<double> {
      if (measure_pose(cfg, calib, ctl, pose_file) != kExitOk) return std::nullopt;
      const auto pose = read_pose_file(pose_file);
      if (!pose) return std::nullopt;
      const double a = arm_angle(m, *pose);
      std::printf("tilt: the arm is at %.2f deg\n", a);
      std::fflush(stdout);
      return a;
    };
    std::optional<double> at = angle();
    if (!at) {   // out of view: first back by the count
      tilt_to(board, cfg, 0);
      if (!(at = angle())) return;
    }
    set_tilt_position(cfg, *at);
    r = std::abs(*at) <= kLevel ? TiltReach{TiltReach::End::There, *at}
                                : reach_tilt(0, *at, [&](double t) { tilt_to(board, cfg, t); }, angle, [&](double a) { set_tilt_position(cfg, a); }, kLevel);
  });
  using End = TiltReach::End;
  if (r.end == End::NoDots) {
    std::cerr << "scanner: tilt: the dots are not seen, so level could not be checked (the arm is where the counted steps say: " << tilt_position(cfg) << " deg)\n";
    return kExitFail;
  }
  if (r.end == End::Blocked) {
    std::cerr << "scanner: tilt: the arm does not follow the motor (it is at " << r.angle_deg << " deg): something is in its way, or check the tilt motor\n";
    return kExitFail;
  }
  std::printf("tilt: home, the arm is within %.2f deg of level\n", std::abs(r.angle_deg));
  return kExitOk;
}
}  // namespace

// Back to level. With a turntable calibration the dots say where that is; the counted steps bring them into view if needed.
int run_tilt_home(const Config& cfg) {
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("tilt: motor board firmware updated\n");
  MotorBoard board(cfg.motor.device);
  SignalCleanupScope stop([&] { board.send("STOP"); board.send("OFF TILT"); });
  const ReleaseTilt release(board);
  add_counted(board, cfg);
  auto move = [&](double d) { move_tilt(board, cfg, d, cfg.motor.tilt_ratio, cfg.motor.tilt_deg_per_s); };
  const std::filesystem::path cf = calib_file(cfg);
  std::optional<CalibFile> calib;
  if (std::filesystem::exists(cf)) calib = load_calib(cf);
  if (!calib || !calib->turntable) {
    std::printf("tilt: no turntable calibration: home by the counted steps only\n");
    if (const double at = tilt_position(cfg); std::abs(at) >= 0.05) move(-at);
    return kExitOk;
  }
  const Rigid axis_from_rig = calib->turntable->rig_from_axis.inverse();
  const std::filesystem::path pose_file = "/run/scanner/home_pose.json";
  const std::optional<Machine> machine = machine_from(*calib->turntable);
  if (machine && machine->tilt) return home_calibrated(cfg, *calib, *machine, board);
  TiltHomeResult r;
  CaptureConfig cap = cfg.capture;
  cap.gain = cfg.turntable.gain;
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {
    r = home_tilt(
        [&]() -> std::optional<cv::Vec2d> {
          if (measure_pose(cfg, *calib, ctl, pose_file) != kExitOk) return std::nullopt;
          const auto pose = read_pose_file(pose_file);
          if (!pose) return std::nullopt;
          const AxisPose a = axis_pose(axis_from_rig, *pose);
          std::printf("tilt: the disc is tilted %.2f deg\n", a.tilt_deg);
          std::fflush(stdout);
          return cv::Vec2d(a.tilt_x_deg, a.tilt_y_deg);
        },
        move, tilt_position(cfg));
  });
  using End = TiltHomeResult::End;
  if (r.end == End::NoDots) {
    std::cerr << "scanner: tilt: the dots are not seen, so level could not be checked (the arm is where the counted steps say: "
              << tilt_position(cfg) << " deg)\n";
    return kExitFail;
  }
  if (r.end == End::NoResponse) {
    std::cerr << "scanner: tilt: the arm does not move the disc (tilt left " << r.left_deg << " deg): check the tilt motor\n";
    return kExitFail;
  }
  set_tilt_position(cfg, 0);
  std::printf("tilt: home, the disc is within %.2f deg of level%s\n", r.left_deg,
              r.end == End::Offset ? " (the rest is not along the tilt axis)" : "");
  return kExitOk;
}
}  // namespace scanner
