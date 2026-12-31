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
#include "turntable/tilt_home.hpp"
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
      if (measure_pose(cfg, calib, ctl, kPoseFile, nullptr, expect_deg) != kExitOk) return std::nullopt;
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

    const std::vector<double> angles = tilt_calib_angles(cfg.motor.tilt_min_deg, cfg.motor.tilt_max_deg);
    if (angles.empty()) {
      std::printf("turntable-calib: motor.tilt_min_deg and tilt_max_deg are 0: the arm is not moved, tilt axis not calibrated\n");
      return;
    }
    // Loosens the gear, then looks whether the arm is still level: a stuck gear loses steps, and the count does not know.
    // false: it is not, and does not get there. The angles would then not be what the count says: do not tilt.
    auto loosen = [&] {
      loosen_tilt(*board, cfg);
      const TiltHomeResult r = home_tilt(
          [&]() -> std::optional<cv::Vec2d> {
            const auto m = measure(std::nullopt);
            if (!m) return std::nullopt;
            const AxisPose a = axis_pose(axis_from_rig, m->pose);
            return cv::Vec2d(a.tilt_x_deg, a.tilt_y_deg);
          },
          [&](double d) { tilt_to(*board, cfg, tilt_position(cfg) + d); }, 0, /*tolerance_deg=*/0.5);
      if (r.end != TiltHomeResult::End::Level) {
        if (r.end == TiltHomeResult::End::NoDots) std::printf("turntable-calib: tilt axis: the dots are not seen after loosening the gear: the arm is not tilted\n");
        else std::printf("turntable-calib: tilt axis: the arm stays %.1f deg from level after loosening the gear: something is in its way, or the tilt motor slips\n", r.left_deg);
        return false;
      }
      set_tilt_position(cfg, 0);
      return true;
    };
    std::ofstream(tilted_mark(cfg)) << "1\n";
    std::vector<TiltSample> samples;
    const std::optional<Machine> machine = machine_from(*calib.turntable);   // still without the tilt axis: where level is
    std::ofstream log(std::filesystem::path(cfg.capture.calib_dir) / "tilt_calib.csv");   // test record, also of a refused result
    log << "run,target_deg,from_deg,arm_deg\n";
    bool follows = true;
    cv::Vec3d positive(0, 0, 0);   // the way the arm turns for a positive angle
    for (int turn = 0; turn < 2 && follows; ++turn) {
      board->command(scan_move_command(kTurnBetweenDeg), 60s);   // and the motor then holds the disc while the arm moves
      if (turn == 0 && !loosen()) break;
      const auto level = measure(std::nullopt);
      if (!level) continue;
      // The arm's angle from the dots, against level as the turn calibration found it, not where this turn happened to start.
      const Rigid zero = machine ? machine_pose(*machine, level->theta_deg, 0) : level->pose;
      double at = cv::norm(positive) > 0 ? signed_tilt(zero, level->pose, 0, positive) : 0;
      set_tilt_position(cfg, at);
      for (double a : angles) {
        std::printf("turntable-calib: tilt axis: arm to %.0f deg\n", a);
        std::fflush(stdout);
        tilt_to(*board, cfg, a);
        const auto m = measure(level->theta_deg);
        if (!m) { at = tilt_position(cfg); continue; }   // out of view there: by the count, and on to the next angle
        // The dots say where the arm is, and the count takes it: errors do not add up toward the end of the range.
        const double got = signed_tilt(zero, m->pose, a, positive), asked = a - at, moved = got - at;
        std::printf("turntable-calib: tilt axis: the arm is at %.1f deg\n", got);
        log << turn << ',' << a << ',' << at << ',' << got << std::endl;
        at = got;
        set_tilt_position(cfg, got);
        samples.push_back({a, level->pose, m->pose});
        if (std::abs(asked) >= 2 && moved / asked < 0.5) {   // a smaller move says nothing
          std::printf("turntable-calib: tilt axis: the arm stopped at %.1f deg on its way to %.0f: something is in its way, or the tilt motor does not turn it\n", got, a);
          follows = false;
          break;
        }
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
    log << "# scale " << axis->scale << ", largest dot error " << axis->residual_mm << " mm\n";
    if (!tilt_axis_usable(*axis)) {
      std::printf("turntable-calib: tilt axis: NOT calibrated: the arm does not turn about one rigid axis (does the disc or the arm have play?)\n");
      return;
    }
    calib.turntable->tilt_axis = axis;
  }, [&] { if (board) try { board->send("STOP"); board->send("OFF"); board->send("OFF TILT"); } catch (...) {} });
}
}  // namespace scanner
