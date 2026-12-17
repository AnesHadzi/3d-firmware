#include <chrono>
#include <cstdio>
#include <iostream>
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "common/errors.hpp"
#include "turntable/track_config.hpp"
#include "turntable/turntable_calib.hpp"
namespace fs = std::filesystem;
namespace scanner {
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
  const auto t0 = clock::now();
  auto last = t0;
  auto secs = [&] { return std::chrono::duration<double>(clock::now() - t0).count(); };
  CaptureConfig cap = cfg.capture;
  cap.gain = tc.gain;
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {
    const StereoPair snap = ctl.snapshot(false, false);   // laser and LED off; also proves both cameras deliver
    require_frame_size(calib, {snap.f0.img.width, snap.f0.img.height}, {snap.f1.img.width, snap.f1.img.height});
    std::printf("turntable-calib: turn the empty disc by hand, one full turn, slowly (about 10 deg per second, 5 deg per frame is too fast); laser off\n");
    std::fflush(stdout);
    ctl.stream([&](StereoPair&& p) {
      const PoseEstimate e = cal.add(p.f0.img, p.f1.img, p.f0.ts_ns);
      if (std::chrono::duration<double>(clock::now() - last).count() >= 1.0) {
        last = clock::now();
        if (e.valid)
          std::printf("turntable-calib: turn %.0f of %.0f deg, %d frames kept, dots %d+%d, rms %.2f px%s\n", cal.turn_deg(),
                      tc.calib_min_turn_deg, cal.frames(), e.n_used[0], e.n_used[1], e.rms_px, std::abs(e.step_deg) > 2.5 ? " (too fast!)" : "");
        else
          std::printf("turntable-calib: dots not found (both cameras must see the bevel dots; is the disc lit and in focus?)\n");
        std::fflush(stdout);
      }
      if (cal.turn_deg() >= tc.calib_min_turn_deg && cal.frames() >= 60) return false;
      if (secs() > tc.calib_max_seconds) return false;
      return true;
    }, /*laser=*/false, tc.exposure_us);
  });
  try {
    calib.turntable = cal.finish(tc.calib_min_turn_deg, 60);
  } catch (const CalibError& e) {
    std::cerr << "scanner: " << e.what() << "\n";
    return kExitCalib;
  }
  const TurntableCalib& t = *calib.turntable;
  save_calib(cf, calib);
  std::printf("turntable-calib: done. %d frames over %.0f deg, dot rms %.3f px, ring radius %.2f mm (CAD %.2f), wobble: axis %.3f deg, sideways %.3f mm\n",
              t.frames, t.turn_deg, t.rms_px, t.ring_radius_mm, tc.ring_radius_mm, t.tilt_std_deg, t.shift_std_mm);
  if (std::abs(t.ring_radius_mm - tc.ring_radius_mm) > 0.5)
    std::printf("warning: the ring radius differs by %.2f mm from the CAD value: the camera calibration (baseline) or the printed disc is off\n", t.ring_radius_mm - tc.ring_radius_mm);
  return kExitOk;
}
}  // namespace scanner
