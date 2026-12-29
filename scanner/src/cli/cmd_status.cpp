#include <cerrno>
#include <cstdio>
#include <cstring>
#include <unistd.h>
#include <fstream>
#include <functional>
#include <iostream>
#include "calib/calib_file.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hw_lock.hpp"
#include "common/util.hpp"
#include "common/version.hpp"
#include "io/output_pin.hpp"
#include "io/pulse_source.hpp"
#include "io/trigger_mode.hpp"
#include "storage/session.hpp"
#ifdef SCANNER_WITH_LIBCAMERA
#include "camera/libcamera_system.hpp"
#endif
namespace fs = std::filesystem;
namespace scanner {
namespace {
enum class Level { Ok, Fail, Warn };   // Warn: informational, does not change the exit code
struct Line { Level level; std::string text; };

// Runs one check; an exception becomes a FAIL line.
void check(std::vector<Line>& out, const std::string& what, const std::function<Line()>& f) {
  try {
    Line l = f();
    l.text = what + ": " + l.text;
    out.push_back(std::move(l));
  } catch (const std::exception& e) {
    out.push_back({Level::Fail, what + ": " + e.what()});
  } catch (...) {
    out.push_back({Level::Fail, what + ": unknown error"});
  }
}
std::string fmt(const char* f, double v) { char b[64]; std::snprintf(b, sizeof b, f, v); return b; }
}  // namespace

int run_status(const Config& cfg, const fs::path& config_file) {
  std::vector<Line> lines;
  lines.push_back({Level::Ok, std::string("version: ") + SCANNER_VERSION});
  lines.push_back({Level::Ok, "config: " + config_file.string()});
  check(lines, "trigger mode", [&]() -> Line {
    const fs::path p = cfg.io.trigger_mode_param;
    if (!fs::exists(p)) return {Level::Fail, p.string() + " missing (imx296 driver not loaded?)"};
    std::ifstream in(p);
    std::string v;
    in >> v;
    return {trigger_mode_enabled(p) ? Level::Ok : Level::Fail, p.string() + " = " + v};
  });
#ifdef SCANNER_WITH_LIBCAMERA
  std::vector<std::string> ids;
  check(lines, "cameras", [&]() -> Line {
    HwLock lock;   // a capture in another process owns the cameras: report busy instead of probing
    LibcameraSystem sys(cfg.capture.libcamera_config);   // lists only, acquires nothing
    ids = sys.camera_ids();
    std::string all;
    for (const auto& i : ids) all += (all.empty() ? "" : ", ") + i;
    return {ids.size() >= 2 ? Level::Ok : Level::Fail, std::to_string(ids.size()) + " found (" + all + ")"};
  });
  const std::pair<const char*, std::string> wanted[2] = {{"cam0", cfg.io.cam0_id_match}, {"cam1", cfg.io.cam1_id_match}};
  for (const auto& [name, match] : wanted)
    check(lines, name, [&]() -> Line {
      std::string hit;
      int n = 0;
      for (const auto& i : ids)
        if (i.find(match) != std::string::npos) { hit = i; ++n; }
      if (n == 1) return {Level::Ok, hit};
      return {Level::Fail, n == 0 ? "no camera id contains '" + match + "'" : "several ids contain '" + match + "'"};
    });
#else
  lines.push_back({Level::Fail, "cameras: this build has no libcamera support"});
#endif
  check(lines, "PWM", [&]() -> Line {   // read-only: constructing SysfsPwm would stop a capture in another process
    auto chip = find_pwm_chip(cfg.io.pwm_sysfs, cfg.io.pwm_device_suffix);
    if (!chip)
      return {Level::Fail, "no pwmchip whose device ends in '" + cfg.io.pwm_device_suffix + "' under " + cfg.io.pwm_sysfs +
                               " (dtoverlay=pwm,pin=18,func=2?)"};
    const fs::path ch = *chip / ("pwm" + std::to_string(cfg.io.pwm_channel));
    std::string state = fs::is_directory(ch) ? "channel " + std::to_string(cfg.io.pwm_channel) + " exported, enable=" +
                                                   read_word(ch / "enable")
                                             : "channel " + std::to_string(cfg.io.pwm_channel) + " not exported";
    return {Level::Ok, chip->string() + " (" + state + ")"};
  });
  check(lines, "PWM export", [&]() -> Line {   // read-only: access(W_OK), no write
    auto chip = find_pwm_chip(cfg.io.pwm_sysfs, cfg.io.pwm_device_suffix);
    if (!chip) return {Level::Fail, "no pwmchip (see PWM)"};
    const fs::path e = *chip / "export";
    if (::access(e.c_str(), W_OK) == 0) return {Level::Ok, e.string() + " writable"};
    return {Level::Fail, e.string() + " not writable: " + std::strerror(errno) +
                             " (user not in group gpio, or udev pwm rule missing?)"};
  });
#ifdef SCANNER_WITH_GPIOD
  check(lines, "GPIO", [&]() -> Line {
    return {Level::Ok, find_gpio_chip(cfg.io.gpio_chip_label) + " labeled '" + cfg.io.gpio_chip_label + "'"};
  });
#else
  lines.push_back({Level::Fail, "GPIO: this build has no libgpiod support"});
#endif
  check(lines, "disk", [&]() -> Line {
    const double gb = free_space_gb(cfg.capture.sessions_dir);
    return {gb >= cfg.capture.min_free_gb ? Level::Ok : Level::Fail,
            fmt("%.2f GB free", gb) + " in " + cfg.capture.sessions_dir + fmt(" (need %.2f GB)", cfg.capture.min_free_gb)};
  });
  check(lines, "calib", [&]() -> Line {
    const fs::path f = calib_file(cfg);
    if (!fs::exists(f)) return {Level::Warn, f.string() + " missing: calibrate the cameras and the turntable"};
    const CalibFile c = load_calib(f);
    Line l{Level::Ok, f.string() + " (created " + c.created + fmt(", stereo rms %.3f px)", c.rms_stereo)};
    if (c.turntable) l.text += fmt("; turntable rms %.3f px", c.turntable->rms_px) + " (" + c.turntable->date + ")";
    else { l.level = Level::Warn; l.text += "; no turntable calibration: run 'scanner turntable-calib'"; }
    return l;
  });
  bool all_ok = true;
  for (const Line& l : lines) {
    const char* tag = l.level == Level::Ok ? "OK  " : l.level == Level::Warn ? "WARN" : "FAIL";
    if (l.level == Level::Fail) all_ok = false;
    std::cout << tag << " " << l.text << "\n";
  }
  return all_ok ? kExitOk : kExitFail;
}
}  // namespace scanner
