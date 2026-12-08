#pragma once
#include <filesystem>
#include <stdexcept>
namespace scanner {
inline constexpr const char* kHwLockFile = "/run/scanner/hw.lock";
inline constexpr const char* kHwBusyMessage = "busy (another scanner command or the web UI is using the hardware)";
struct HwBusyError : std::runtime_error { HwBusyError() : std::runtime_error(kHwBusyMessage) {} };
// Exclusive, non-blocking flock() on the hardware lock file for the lifetime of the object. Every command that opens
// the cameras holds it; `off` never takes it. Throws HwBusyError if another process holds it, HardwareError if the
// file cannot be opened.
class HwLock {
public:
  explicit HwLock(const std::filesystem::path& file = kHwLockFile);
  ~HwLock();
  HwLock(const HwLock&) = delete;
  HwLock& operator=(const HwLock&) = delete;
private:
  int fd_ = -1;
};
}  // namespace scanner
