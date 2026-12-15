#include <cstdio>
#include <fstream>
#include "capture/capture_controller.hpp"
#include "capture/preview.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
fs::path default_preview_save_dir(const Config& cfg) {
  return fs::path(cfg.capture.sessions_dir).parent_path() / "frames";
}
}  // namespace

int run_preview_cmd(const Config& cfg, const PreviewCmdOptions& o) {
  PreviewControl init;
  init.exp_us = o.exp_us.value_or(cfg.capture.exposure_us);
  init.gain = o.gain.value_or(cfg.capture.gain);
  init = parse_preview_control("{}", init);   // clamp
  {   // the server may have written control.json already: its save counter is the starting point
    std::ifstream in(o.dir / "control.json");
    if (in) init = parse_preview_control(std::string(std::istreambuf_iterator<char>(in), {}), init);
  }
  CaptureConfig cap = cfg.capture;
  cap.gain = init.gain;
  PreviewOptions po;
  po.dir = o.dir;
  po.rotate_deg = cfg.capture.rotate_deg;
  po.max_fps = cfg.capture.fps;   // full rate: the page shows the measured capture and view rates
  po.save_dir = o.save_dir.empty() ? default_preview_save_dir(cfg) : o.save_dir;
  std::printf("preview: exposure %.0f us, gain %.2f, views in %s, saves to %s\n", init.exp_us, init.gain,
              po.dir.string().c_str(), po.save_dir.string().c_str());
  std::fflush(stdout);
  with_capture(cfg, cap, [&](CaptureController&, Hardware& hw) {
    run_preview(*hw.cam0, *hw.cam1, *hw.pulses, po, init);
  });
  std::printf("preview: stopped (page closed)\n");
  return kExitOk;
}
}  // namespace scanner
