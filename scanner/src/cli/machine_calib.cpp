#include "cli/machine_calib.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "cli/pose_scan.hpp"
#include "io/motor_board.hpp"
#include "turntable/machine.hpp"
#include "turntable/pose_measure.hpp"
namespace scanner {
namespace {
constexpr int kNoiseRuns = 20;
constexpr double kTurnBetweenDeg = 90;    // the tilts are measured at two turns, so the dots' own errors average out
const char* kPoseFile = "/run/scanner/calib_pose.json";

struct Measured { Rigid pose; double theta_deg; };

// Lies in the calibration directory while the arm is out of level for the calibration.
std::filesystem::path tilted_mark(const Config& cfg) { return std::filesystem::path(cfg.capture.calib_dir) / "tilt_calib_running"; }
}  // namespace

bool machine_calib_may_start(const Config& cfg, MotorBoard& board) {
  const double at = tilt_sync(board, cfg);   // also takes up what a stopped move had left uncounted
  std::error_code ec;
  if (!std::filesystem::exists(tilted_mark(cfg), ec) || std::abs(at) < 0.5) return true;
  std::fprintf(stderr, "scanner: turntable-calib: a stopped calibration left the arm tilted (%.0f deg): press Home first\n", at);
  return false;
}

void machine_calib(const Config& cfg, CalibFile& calib, MotorBoard* board) {
  using namespace std::chrono_literals;
  const Rigid axis_from_rig = calib.turntable->rig_from_axis.inverse();
  CaptureConfig cap = cfg.capture;
  cap.gain = cfg.turntable.gain;
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {
    auto measure = [&](std::optional<double> expect_deg) -> std::optional<Measured> {
      if (measure_pose(cfg, calib, ctl, kPoseFile, false, nullptr, expect_deg) != kExitOk) return std::nullopt;
      const auto pose = read_pose_file(kPoseFile);
      if (!pose) return std::nullopt;
      return Measured{*pose, axis_pose(axis_from_rig, *pose).theta_deg};
    };

    std::printf("turntable-calib: noise: measuring the same position %d times\n", kNoiseRuns);
    std::fflush(stdout);
    std::vector<Rigid> same;
    for (int i = 0; i < kNoiseRuns; ++i) {
      const auto m = measure(std::nullopt);
      if (!m) break;   // the dots are not seen: do not wait out the timeout twenty times
      same.push_back(m->pose);
    }
    const PoseNoise noise = pose_noise(axis_from_rig, same);
    std::printf("turntable-calib: noise: %d measurements: turn %.4f deg, tilt %.4f deg, position %.4f mm\n", noise.n,
                noise.turn_deg, noise.tilt_deg, noise.shift_mm);
    if (!board) {
      std::printf("turntable-calib: no motor board: tilt axis not calibrated\n");
      return;
    }

    const std::vector<double> angles = tilt_calib_angles(cfg.motor.scan_tilts_deg);
    if (angles.empty()) {
      std::printf("turntable-calib: motor.scan_tilts_deg is empty: the arm is not moved, tilt axis not calibrated\n");
      return;
    }
    std::ofstream(tilted_mark(cfg)) << "1\n";
    std::vector<TiltSample> samples;
    for (int turn = 0; turn < 2; ++turn) {
      board->command(scan_move_command(kTurnBetweenDeg), 60s);   // and the motor then holds the disc while the arm moves
      const auto level = measure(std::nullopt);
      if (!level) continue;
      for (double a : angles) {
        std::printf("turntable-calib: tilt axis: arm to %.0f deg\n", a);
        std::fflush(stdout);
        tilt_to(*board, cfg, a);
        if (const auto m = measure(level->theta_deg)) samples.push_back({a, level->pose, m->pose});
      }
      tilt_to(*board, cfg, 0);
    }
    std::error_code ec;
    std::filesystem::remove(tilted_mark(cfg), ec);
    std::optional<TiltAxis> axis = fit_tilt_axis(samples);
    if (!axis) {
      std::printf("turntable-calib: tilt axis: NOT calibrated, the dots were seen at only %zu tilted positions\n", samples.size());
      return;
    }
    axis->residual_mm = tilt_fit_error(calib.turntable->table, *axis, samples);
    std::printf("turntable-calib: tilt axis: %zu positions, turned/commanded %.3f, largest dot error %.3f mm\n",
                samples.size(), axis->scale, axis->residual_mm);
    if (!tilt_axis_usable(*axis)) {
      std::printf("turntable-calib: tilt axis: NOT calibrated: the arm did not move as asked, or not about one rigid axis\n");
      return;
    }
    calib.turntable->tilt_axis = axis;
  }, [&] { if (board) try { board->send("STOP"); board->send("OFF"); } catch (...) {} });
}
}  // namespace scanner
