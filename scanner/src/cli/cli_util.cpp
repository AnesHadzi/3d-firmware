#include "cli/cli_util.hpp"
#include "cli/hw_lock.hpp"
#include <fstream>
#include <iostream>
#include <nlohmann/json.hpp>
#include "capture/capture_controller.hpp"
#include "cli/hardware.hpp"
#include "cli/signals.hpp"
#include "common/errors.hpp"
#include "common/util.hpp"
namespace fs = std::filesystem;
namespace scanner {
fs::path laser_axis_file(const Config& cfg) { return fs::path(cfg.capture.calib_dir) / "laser_axis.json"; }
fs::path calib_file(const Config& cfg) { return fs::path(cfg.capture.calib_dir) / "calib.json"; }

void record_camera_ids(const fs::path& session_dir, const std::string& id0, const std::string& id1) {
  const fs::path f = session_dir / "session.json";
  nlohmann::json j;
  {
    std::ifstream in(f);
    if (!in) throw CaptureError("cannot read " + f.string());
    try { in >> j; } catch (const std::exception& e) { throw CaptureError("cannot parse " + f.string() + ": " + e.what()); }
  }
  const nlohmann::json ids = {{"cam0", id0}, {"cam1", id1}};
  if (j.contains("camera_ids") && !j["camera_ids"].is_null()) {
    if (j["camera_ids"] != ids)
      std::cerr << "warning: camera ids differ from those recorded in " << f.string() << " (" << j["camera_ids"].dump()
                << " vs " << ids.dump() << ")\n";
    return;
  }
  j["camera_ids"] = ids;
  write_file(f, j.dump(2) + "\n");
}

void with_capture(const Config& cfg, const CaptureConfig& cap,
                  const std::function<void(CaptureController&, Hardware&)>& body, const std::function<void()>& on_stop) {
  HwLock lock;   // before opening anything: another command or the web UI may be using the hardware
  Hardware hw = open_hardware(cfg);
  struct Finish {   // runs after the controller (and its all-off) on every exit
    Hardware& hw;
    ~Finish() {
      if (hw.cam0) hw.cam0->stop();
      if (hw.cam1) hw.cam1->stop();
      warn_if_pwm_enabled(hw.pwm_channel_dir);
    }
  } finish{hw};
  CaptureController ctl(*hw.cam0, *hw.cam1, *hw.pulses, *hw.laser, *hw.led, cap);
  auto stop_all = [&] {
    ctl.all_off();
    if (on_stop) try { on_stop(); } catch (...) {}
  };
  SignalCleanupScope sig(stop_all);
  try {
    ctl.start_cameras();
    body(ctl, hw);
  } catch (...) {
    stop_all();   // before the scope clears the signal cleanup: no window with the laser on and no handler
    throw;
  }
  stop_all();
}
}  // namespace scanner
