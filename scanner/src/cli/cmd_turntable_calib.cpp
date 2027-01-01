#include <chrono>
#include <cstdio>
#include <iostream>
#include <memory>
#include "calib/calib_file.hpp"
#include "calib/cameras_moved.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "cli/machine_calib.hpp"
#include "common/errors.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
#include "storage/session.hpp"
#include "turntable/center_offset.hpp"
#include "turntable/track_config.hpp"
#include "turntable/turntable_calib.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
// With the motor board: a little more than the turn that ends the calibration, so a late lock on the dots still gets a full turn.
constexpr double kMotorTurnDeg = 380, kMotorDegPerS = 10, kMotorStopAtDeg = 360;
}
int run_turntable_calib(const Config& cfg) {
  using clock = std::chrono::steady_clock;
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: turntable-calib: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  CalibFile calib = load_calib(cf);
  TurntableCalibrator cal(calib.model, geometry_from(cfg.turntable), track_params_from(cfg.turntable));
  const TurntableConfig& tc = cfg.turntable;
  auto t0 = clock::now();
  auto last = t0;
  auto secs = [&] { return std::chrono::duration<double>(clock::now() - t0).count(); };
  std::unique_ptr<MotorBoard> board;   // connected: the motor turns the disc, else the user does
  if (fs::exists(cfg.motor.device)) {
    using namespace std::chrono_literals;
    if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("turntable-calib: motor board firmware updated\n");
    board = std::make_unique<MotorBoard>(cfg.motor.device);
    board->command("MOVE 0", 5s);   // fails here, before the cameras open, if the motor has no power
    board->command("OFF", 2s);
    if (!machine_calib_may_start(cfg, *board)) return kExitFail;
  }
  const double stop_at_deg = board ? kMotorStopAtDeg : tc.calib_min_turn_deg;
  const double max_seconds = board ? kMotorTurnDeg / kMotorDegPerS + 10 : tc.calib_max_seconds;
  CaptureConfig cap = cfg.capture;
  cap.gain = tc.gain;
  std::vector<std::pair<int, StereoPair>> pictures;   // test record: every 10th stored frame, written after the turn
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {
    const StereoPair snap = ctl.snapshot(false, false);   // laser and LED off; also proves both cameras deliver
    require_frame_size(calib, {snap.f0.img.width, snap.f0.img.height}, {snap.f1.img.width, snap.f1.img.height});
    if (board) std::printf("turntable-calib: the motor turns the disc, it must be empty; laser off\n");
    else std::printf("turntable-calib: turn the empty disc by hand, one full turn, slowly (about 10 deg per second, 5 deg per frame is too fast); laser off\n");
    std::fflush(stdout);
    t0 = last = clock::now();
    if (board) board->send("MOVE " + std::to_string(kMotorTurnDeg) + " " + std::to_string(kMotorDegPerS));
    ctl.stream([&](StereoPair&& p) {
      const int stored = cal.frames();
      const PoseEstimate e = cal.add(p.f0.img, p.f1.img, p.f0.ts_ns);
      if (cal.frames() < stored) pictures.clear();   // the lock was lost: the frames are counted anew
      if (cal.frames() > stored && (cal.frames() - 1) % 10 == 0) pictures.emplace_back(cal.frames() - 1, p);
      if (std::chrono::duration<double>(clock::now() - last).count() >= 1.0) {
        last = clock::now();
        if (e.valid)
          std::printf("turntable-calib: turn %.0f of %.0f deg, %d frames kept, dots %d+%d, rms %.2f px%s\n", cal.turn_deg(),
                      stop_at_deg, cal.frames(), e.n_used[0], e.n_used[1], e.rms_px, std::abs(e.step_deg) > 2.5 ? " (too fast!)" : "");
        else
          std::printf("turntable-calib: dots not found (both cameras must see the bevel dots; is the disc lit and in focus?)\n");
        std::fflush(stdout);
      }
      if (cal.turn_deg() >= stop_at_deg && cal.frames() >= 60) return false;
      if (secs() > max_seconds) return false;
      return true;
    }, /*laser=*/false, tc.exposure_us);
  }, [&] { if (board) try { board->send("STOP"); board->send("OFF"); } catch (...) {} });   // on every exit and on Stop
  // Test record of every dot, next to calib.json: also written when the result is refused.
  auto record = [&] {
    for (size_t k = 0; k < cal.dot_log().size(); ++k) write_dot_log(cf.parent_path() / "turntable_dots.csv", int(k), k > 0, cal.dot_log()[k]);
  };
  try {
    const fs::path dir = cf.parent_path() / "turntable_frames";
    fs::remove_all(dir);
    for (const auto& [run, pair] : pictures) {   // named by the run column of turntable_dots.csv
      char name[32];
      std::snprintf(name, sizeof name, "frame_%03d", run);
      write_stereo_png16(dir, name, pair);
    }
  } catch (const std::exception& e) { std::fprintf(stderr, "turntable-calib: warning: pictures not saved: %s\n", e.what()); }
  try {
    calib.turntable = cal.finish(tc.calib_min_turn_deg, 60);
    record();
  } catch (const CalibError& e) {
    record();
    std::cerr << "scanner: " << e.what() << "\n";
    return kExitCalib;
  }
  const TurntableCalib& t = *calib.turntable;
  save_calib(cf, calib);
  set_tilt_position(cfg, 0);   // where the axis was measured is level: Home and the scan tilts count from here
  std::printf("turntable-calib: the arm's position now counts as level\n");
  std::printf("turntable-calib: done. %d frames over %.0f deg, dot rms %.3f px, ring radius %.2f mm (CAD %.2f), wobble: axis %.3f deg, sideways %.3f mm\n",
              t.frames, t.turn_deg, t.rms_px, t.ring_radius_mm, tc.ring_radius_mm, t.tilt_std_deg, t.shift_std_mm);
  const cv::Vec3d turn = t.cam1_turn * (180 / CV_PI);
  std::printf("turntable-calib: camera 1 stands %.3f deg off the camera calibration (up/down %.3f, sideways %.3f, roll %.3f): the camera calibration is not changed\n",
              cv::norm(turn), turn[0], turn[1], turn[2]);
  if (cv::norm(turn) > kCamsMovedDeg)
    std::printf("turntable-calib: WARNING that is more than warming up, a camera has moved since the camera calibration: calibrate the cameras, then the turntable\n");
  const double off = cv::norm(t.center_offset_mm);
  std::printf("turntable-calib: the disc center sits %.2f mm off the motor axis (tells the quarter turns apart from %.1f mm)\n", off, kMinCenterOffsetMm);
  if (off < kMinCenterOffsetMm) std::printf("warning: the disc is too well centered for that: a scan can number the dots a quarter turn (90 deg) off\n");
  if (std::abs(t.ring_radius_mm - tc.ring_radius_mm) > 0.5)
    std::printf("warning: the ring radius differs by %.2f mm from the CAD value: the camera calibration (baseline) or the printed disc is off\n", t.ring_radius_mm - tc.ring_radius_mm);
  std::printf("turntable-calib: turntable play: up to %.3f deg, %.3f mm from a perfect turn\n", t.play_deg, t.play_mm);
  // The turn calibration is saved; noise and tilt axis come on top of it.
  machine_calib(cfg, calib, board.get());
  if (calib.turntable->tilt_axis) save_calib(cf, calib);
  return kExitOk;
}
}  // namespace scanner
