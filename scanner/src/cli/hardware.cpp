#include "cli/hardware.hpp"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <unistd.h>
#include <iostream>
#include "common/errors.hpp"
#include "io/trigger_mode.hpp"
#ifdef SCANNER_WITH_LIBCAMERA
#include "camera/libcamera_system.hpp"
#endif
#ifdef SCANNER_WITH_GPIOD
#include <gpiod.h>
#endif
namespace fs = std::filesystem;
namespace scanner {
namespace {
bool ends_with(const std::string& s, const std::string& suffix) {
  return s.size() >= suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}
std::string device_target(const fs::path& chip) {
  std::error_code ec;
  fs::path canon = fs::canonical(chip / "device", ec);
  if (!ec) return canon.string();
  fs::path link = fs::read_symlink(chip / "device", ec);
  return ec ? std::string() : link.string();
}
}  // namespace

Hardware open_hardware(const Config& cfg) {
  ensure_trigger_mode(cfg.io.trigger_mode_param);
  Hardware hw;
#ifdef SCANNER_WITH_GPIOD
  hw.laser = make_gpiod_pin(cfg.io.gpio_chip_label, cfg.io.laser_gpio, "scanner-laser");
  hw.led = make_gpiod_pin(cfg.io.gpio_chip_label, cfg.io.led_gpio, "scanner-led");
#else
  throw HardwareError("this build has no libgpiod support (SCANNER_WITH_GPIOD=OFF)");
#endif
  auto pwm = std::make_unique<SysfsPwm>(cfg.io.pwm_sysfs, cfg.io.pwm_device_suffix, cfg.io.pwm_channel);
  hw.pwm_channel_dir = pwm->channel_dir();
  hw.pulses = std::move(pwm);
#ifdef SCANNER_WITH_LIBCAMERA
  LibcameraSystem sys(cfg.capture.libcamera_config);   // the cameras keep the CameraManager alive
  hw.cam0 = sys.open(cfg.io.cam0_id_match, 0);
  hw.cam1 = sys.open(cfg.io.cam1_id_match, 1);
#else
  throw HardwareError("this build has no libcamera support (SCANNER_WITH_LIBCAMERA=OFF)");
#endif
  return hw;
}

std::optional<fs::path> find_pwm_chip_readonly(const fs::path& sysfs_root, const std::string& device_suffix) {
  std::optional<fs::path> best;
  std::error_code ec;
  for (fs::directory_iterator it(sysfs_root, ec), end; !ec && it != end; it.increment(ec)) {
    if (it->path().filename().string().rfind("pwmchip", 0) != 0) continue;
    std::string t = device_target(it->path());
    while (t.size() > 1 && t.back() == '/') t.pop_back();
    if (!t.empty() && ends_with(t, device_suffix) && (!best || it->path().filename() < best->filename())) best = it->path();
  }
  return best;
}

std::string find_gpio_chip_readonly(const std::string& label) {
#ifdef SCANNER_WITH_GPIOD
  std::string seen;
  std::error_code ec;
  for (fs::directory_iterator it("/dev", ec), end; !ec && it != end; it.increment(ec)) {
    const std::string path = it->path().string();
    if (it->path().filename().string().rfind("gpiochip", 0) != 0 || !gpiod_is_gpiochip_device(path.c_str())) continue;
    gpiod_chip* chip = gpiod_chip_open(path.c_str());
    if (!chip) { seen += (seen.empty() ? "" : ", ") + path + " (cannot open: " + std::strerror(errno) + ")"; continue; }
    gpiod_chip_info* info = gpiod_chip_get_info(chip);
    const std::string chip_label = info ? gpiod_chip_info_get_label(info) : "";
    if (info) gpiod_chip_info_free(info);
    gpiod_chip_close(chip);
    if (chip_label == label) return path;
    seen += (seen.empty() ? "" : ", ") + path + "=" + chip_label;
  }
  throw HardwareError("no GPIO chip labeled '" + label + "' (found: " + (seen.empty() ? "none" : seen) + ")");
#else
  throw HardwareError("this build has no libgpiod support (looking for '" + label + "')");
#endif
}

std::string read_pwm_enable(const fs::path& channel_dir) {
  std::ifstream in(channel_dir / "enable");
  std::string s;
  if (in) in >> s;
  return s;
}

bool disable_pwm_if_enabled(const fs::path& sysfs_root, const std::string& device_suffix, int channel,
                            std::string& what) {
  const auto chip = find_pwm_chip_readonly(sysfs_root, device_suffix);
  if (!chip) {
    what = "no pwmchip whose device ends in '" + device_suffix + "' under " + sysfs_root.string() + ": nothing to disable";
    return true;
  }
  const fs::path ch = *chip / ("pwm" + std::to_string(channel));
  if (!fs::is_directory(ch)) {
    what = ch.string() + " not exported: nothing to disable";
    return true;
  }
  const std::string en = read_pwm_enable(ch);
  if (en != "1") {
    what = ch.string() + " already disabled (enable=" + (en.empty() ? "?" : en) + ")";
    return true;
  }
  const fs::path f = ch / "enable";
  const int fd = ::open(f.c_str(), O_WRONLY | O_TRUNC | O_CLOEXEC);
  int err = fd < 0 ? errno : 0;
  if (fd >= 0) {
    errno = 0;
    if (::write(fd, "0", 1) != 1) err = errno ? errno : EIO;
    ::close(fd);
  }
  if (err) {
    what = "cannot write 0 to " + f.string() + ": " + std::strerror(err);
    return false;
  }
  what = ch.string() + " disabled";
  return true;
}

void warn_if_pwm_enabled(const fs::path& channel_dir) {
  if (channel_dir.empty()) return;
  if (read_pwm_enable(channel_dir) == "1")
    std::cerr << "warning: PWM " << channel_dir.string() << " is still enabled: run 'echo 0 > "
              << (channel_dir / "enable").string() << "'\n";
}
}  // namespace scanner
