#include <cmath>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include "calib/board.hpp"
#include "calib/calib_report.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "common/errors.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
double pair_dt_us(const fs::path& folder) {
  std::ifstream in(folder / "pair.json");
  nlohmann::json j;
  try { in >> j; return j.at("dt_us").get<double>(); } catch (...) { return NAN; }
}
Session capture_session(const Config& cfg, const std::optional<fs::path>& session) {
  return session ? Session::open(*session) : Session::current(cfg.capture.sessions_dir);
}
}  // namespace

int run_calib_pair(const Config& cfg, const std::optional<fs::path>& session) {
  Session s = capture_session(cfg, session);
  CaptureConfig cap = cfg.capture;
  cap.gain = cap.calib_gain;   // the board is bright: its own, lower gain than the scan
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware& hw) {
    record_camera_ids(s.dir(), hw.cam0->id(), hw.cam1->id());
    const fs::path f = ctl.calib_pair(s);
    std::printf("saved %s (dt_us=%.1f)\n", f.string().c_str(), pair_dt_us(f));
    // Where the board's corners are in both images, so the UI can show what the poses cover so far.
    try {
      const nlohmann::json cj = corners_json(to_gray8(read_png16(f / "cam0.png")), to_gray8(read_png16(f / "cam1.png")), cfg.board);
      write_text_file(f / "corners.json", cj.dump() + "\n");
      std::printf("corners: cam0 %d, cam1 %d%s\n", cj["cam0"]["n"].get<int>(), cj["cam1"]["n"].get<int>(),
                  cj["cam0"]["n"].get<int>() < cfg.limits.min_corners || cj["cam1"]["n"].get<int>() < cfg.limits.min_corners
                      ? " (a camera sees fewer than the corners needed: this pose will not be used by that camera)" : "");
    } catch (const std::exception& e) {
      std::printf("corners: not checked (%s)\n", e.what());
    }
  });
  return kExitOk;
}

int run_stop_set(const Config& cfg, int step, int n, const std::optional<fs::path>& session) {
  if (step < 0) throw CaptureError("--step must be >= 0");
  Session s = capture_session(cfg, session);
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware& hw) {
    record_camera_ids(s.dir(), hw.cam0->id(), hw.cam1->id());
    const std::vector<fs::path> saved = ctl.stop_set(s, step, n);
    double max_dt = 0;
    for (const fs::path& f : saved) max_dt = std::max(max_dt, std::abs(pair_dt_us(f)));
    std::printf("step %03d: saved %zu pairs in %s (max |dt_us|=%.1f)\n", step, saved.size(), s.dir().string().c_str(), max_dt);
  });
  return kExitOk;
}
}  // namespace scanner
