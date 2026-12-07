#include <iostream>
#include <memory>
#include "cli/commands.hpp"
#include "cli/hardware.hpp"
#include "io/output_pin.hpp"
namespace fs = std::filesystem;
namespace scanner {
// Emergency off after a crash (e.g. SIGKILL left the laser on): needs no cameras and does not touch trigger_mode.
int run_off(const Config& cfg) {
  bool ok = true;
  const std::pair<const char*, std::pair<int, const char*>> pins[2] = {
      {"laser", {cfg.io.laser_gpio, "scanner-laser"}}, {"LED", {cfg.io.led_gpio, "scanner-led"}}};
  for (const auto& [name, pin] : pins) {
    const std::string what = std::string(name) + " (GPIO" + std::to_string(pin.first) + ")";
#ifdef SCANNER_WITH_GPIOD
    try {
      std::unique_ptr<OutputPin> p = make_gpiod_pin(cfg.io.gpio_chip_label, pin.first, pin.second);   // requested low
      p->set(false);
      std::cout << "OK   " << what << " off\n";
    } catch (const std::exception& e) {
      std::cout << "FAIL " << what << ": " << e.what() << "\n";
      ok = false;
    }
#else
    std::cout << "FAIL " << what << ": this build has no libgpiod support\n";
    ok = false;
#endif
  }
  std::string msg;
  bool pwm_ok = false;
  try {
    pwm_ok = disable_pwm_if_enabled(cfg.io.pwm_sysfs, cfg.io.pwm_device_suffix, cfg.io.pwm_channel, msg);
  } catch (const std::exception& e) {
    msg = e.what();
  }
  std::cout << (pwm_ok ? "OK   PWM: " : "FAIL PWM: ") << msg << "\n";
  ok = ok && pwm_ok;
  if (!ok) std::cerr << "scanner: off: not everything could be switched off (see FAIL lines above)\n";
  return ok ? kExitOk : kExitFail;
}
}  // namespace scanner
