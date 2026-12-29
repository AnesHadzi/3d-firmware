#pragma once
#include <atomic>
#include <chrono>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
namespace scanner {
class PulseSource {
public:
  virtual ~PulseSource() = default;
  // Active-low pulses: low time = exposure_us - 14.26, period = 1e6/fps. Throws HardwareError if exposure >= period - 100 us.
  virtual void start(double fps, double exposure_us) = 0;
  virtual void stop() = 0;   // idempotent
};
// pwmchipN under sysfs_root whose 'device' link resolves to a path ending in device_suffix, or nullopt; `seen` gets the
// chips there are. Only reads.
std::optional<std::filesystem::path> find_pwm_chip(const std::filesystem::path& sysfs_root, const std::string& device_suffix, std::string* seen = nullptr);
// Linux sysfs PWM on the chip find_pwm_chip finds.
class SysfsPwm : public PulseSource {
public:
  SysfsPwm(std::filesystem::path sysfs_root, std::string device_suffix, int channel);
  ~SysfsPwm() override;      // stops
  void start(double fps, double exposure_us) override;
  void stop() override;
  std::filesystem::path channel_dir() const;   // for status / tests
private:
  friend struct SysfsPwmTestAccess;   // tests replace write_ to log writes and simulate kernel errors
  // Writes value to an attribute file; returns 0 or the errno of the failed open()/write().
  using Writer = std::function<int(const std::filesystem::path&, const std::string&)>;
  // Throws HardwareError on failure; retries EACCES/EPERM until perm_deadline_ (udev chowns pwmN/ after export).
  void write_attr(const std::filesystem::path& file, const std::string& value);
  std::filesystem::path chip_; int channel_; std::atomic<bool> running_{false};
  Writer write_;
  std::chrono::steady_clock::time_point perm_deadline_{};
};
}
