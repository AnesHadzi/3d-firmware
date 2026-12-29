#pragma once
#include <filesystem>
#include <memory>
#include <string>
#include "camera/camera.hpp"
#include "common/config.hpp"
#include "io/output_pin.hpp"
#include "io/pulse_source.hpp"
namespace scanner {
struct Hardware {
  std::unique_ptr<Camera> cam0, cam1; std::unique_ptr<PulseSource> pulses; std::unique_ptr<OutputPin> laser, led;
  std::filesystem::path pwm_channel_dir;   // <pwmchipN>/pwmK, to check after a capture that the PWM is disabled
};
// ensure_trigger_mode, GPIO pins (off), PWM, cameras. Throws HardwareError naming the missing part.
Hardware open_hardware(const Config& cfg);

// For `scanner off`: disables the PWM channel if it is exported and enabled (writes enable=0 only if it reads 1;
// never exports or constructs SysfsPwm). Returns true if the channel is off afterwards (or there is no such
// chip/channel); `what` describes what was found or done, or the error.
bool disable_pwm_if_enabled(const std::filesystem::path& sysfs_root, const std::string& device_suffix, int channel,
                            std::string& what);
// Prints a warning to stderr if the PWM channel is still enabled (all_off swallows a failed stop).
void warn_if_pwm_enabled(const std::filesystem::path& channel_dir);
}  // namespace scanner
