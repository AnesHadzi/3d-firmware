#include "cli/hardware.hpp"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>
#include <iostream>
#include "common/errors.hpp"
#include "common/util.hpp"
#include "io/trigger_mode.hpp"
#ifdef SCANNER_WITH_LIBCAMERA
#include "camera/libcamera_system.hpp"
#endif
namespace fs = std::filesystem;
namespace scanner {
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

bool disable_pwm_if_enabled(const fs::path& sysfs_root, const std::string& device_suffix, int channel,
                            std::string& what) {
  const auto chip = find_pwm_chip(sysfs_root, device_suffix);
  if (!chip) {
    what = "no pwmchip whose device ends in '" + device_suffix + "' under " + sysfs_root.string() + ": nothing to disable";
    return true;
  }
  const fs::path ch = *chip / ("pwm" + std::to_string(channel));
  if (!fs::is_directory(ch)) {
    what = ch.string() + " not exported: nothing to disable";
    return true;
  }
  const std::string en = read_word(ch / "enable");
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
  if (read_word(channel_dir / "enable") == "1")
    std::cerr << "warning: PWM " << channel_dir.string() << " is still enabled: run 'echo 0 > "
              << (channel_dir / "enable").string() << "'\n";
}
}  // namespace scanner
