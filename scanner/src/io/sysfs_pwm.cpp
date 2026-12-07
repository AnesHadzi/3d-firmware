#include "io/pulse_source.hpp"
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <string>
#include <thread>
#include <unistd.h>
#include "common/errors.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
constexpr double kTriggerOffsetUs = 14.26;   // IMX296: exposure = low pulse + 14.26 us
constexpr double kMinGapUs = 100.0;          // exposure must be < period - 100 us

// Plain POSIX write so that sysfs errors (reported by write()) are not swallowed by stream buffering.
int posix_write(const fs::path& file, const std::string& value) {
  int fd = ::open(file.c_str(), O_WRONLY | O_TRUNC | O_CLOEXEC);
  if (fd < 0) return errno;
  ssize_t n = ::write(fd, value.data(), value.size());
  int err = errno;
  ::close(fd);
  if (n < 0) return err;
  return n == ssize_t(value.size()) ? 0 : EIO;
}

// First word of an attribute file ("" if unreadable).
std::string read_attr(const fs::path& file) {
  std::ifstream in(file);
  std::string s;
  if (in) in >> s;
  return s;
}

std::string write_error(const fs::path& file, const std::string& value, int err) {
  return "cannot write '" + value + "' to " + file.string() + ": " + std::strerror(err);
}

bool ends_with(const std::string& s, const std::string& suffix) {
  return s.size() >= suffix.size() && s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// Target of <chip>/device: the canonical path if it resolves (real sysfs), else the raw link text.
std::string device_target(const fs::path& chip) {
  std::error_code ec;
  fs::path dev = chip / "device";
  fs::path canon = fs::canonical(dev, ec);
  if (!ec) return canon.string();
  fs::path link = fs::read_symlink(dev, ec);
  if (!ec) return link.string();
  return {};
}
}  // namespace

SysfsPwm::SysfsPwm(fs::path sysfs_root, std::string device_suffix, int channel)
    : channel_(channel), write_(posix_write) {
  if (channel < 0) throw HardwareError("invalid PWM channel " + std::to_string(channel));
  std::string found;
  std::error_code ec;
  for (fs::directory_iterator it(sysfs_root, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string name = it->path().filename().string();
    if (name.rfind("pwmchip", 0) != 0) continue;
    std::string target = device_target(it->path());
    std::string t = target;
    while (t.size() > 1 && t.back() == '/') t.pop_back();
    if (!t.empty() && ends_with(t, device_suffix)) {
      if (chip_.empty() || it->path().filename() < chip_.filename()) chip_ = it->path();
    }
    found += (found.empty() ? "" : ", ") + name + " -> " + (target.empty() ? "?" : target);
  }
  if (ec) throw HardwareError("cannot list PWM chips in " + sysfs_root.string() + ": " + ec.message());
  if (chip_.empty())
    throw HardwareError("no PWM chip whose device ends in '" + device_suffix + "' under " + sysfs_root.string() +
                        " (found: " + (found.empty() ? "none" : found) + "); is dtoverlay=pwm,pin=18,func=2 set?");
}

SysfsPwm::~SysfsPwm() {
  try { stop(); } catch (...) {}
}

fs::path SysfsPwm::channel_dir() const { return chip_ / ("pwm" + std::to_string(channel_)); }

void SysfsPwm::start(double fps, double exposure_us) {
  if (!(fps > 0) || !std::isfinite(fps)) throw HardwareError("invalid frame rate " + std::to_string(fps));
  const double period_us = 1e6 / fps;
  if (!(exposure_us < period_us - kMinGapUs))
    throw HardwareError("exposure " + std::to_string(exposure_us) + " us must be < period - 100 us (period " +
                        std::to_string(period_us) + " us at " + std::to_string(fps) + " fps)");
  if (!(exposure_us > kTriggerOffsetUs))
    throw HardwareError("exposure " + std::to_string(exposure_us) + " us must be > 14.26 us");
  const long long period_ns = std::llround(period_us * 1000.0);
  const long long duty_ns = std::llround((exposure_us - kTriggerOffsetUs) * 1000.0);

  const fs::path dir = channel_dir();
  perm_deadline_ = {};   // no permission retry unless this call exports the channel
  if (!fs::is_directory(dir)) {
    write_attr(chip_ / "export", std::to_string(channel_));
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(1);
    while (!fs::is_directory(dir)) {
      if (std::chrono::steady_clock::now() > deadline)
        throw HardwareError("PWM channel " + dir.string() + " did not appear after export");
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    // udev changes the group of pwmN/ asynchronously after the export: allow ~1 s of EACCES/EPERM.
    perm_deadline_ = std::chrono::steady_clock::now() + std::chrono::seconds(1);
  }
  // Order matters to the kernel (every write is a full pwm_apply of the resulting state): after the first export
  // period is 0, and a state with period 0 (or duty > period) is rejected. Polarity can only change while disabled.
  if (read_attr(dir / "enable") == "1") {
    try {
      write_attr(dir / "enable", "0");
    } catch (const HardwareError&) {
      if (read_attr(dir / "period") != "0") throw;   // EINVAL with period 0: the channel is not really running
    }
  }
  const fs::path period = dir / "period";
  const int err = write_(period, std::to_string(period_ns));
  if (err == EINVAL && std::atoll(read_attr(dir / "duty_cycle").c_str()) > period_ns) {
    // The kernel rejects period < current duty_cycle (left from a longer exposure): set duty first.
    write_attr(dir / "duty_cycle", std::to_string(duty_ns));
    write_attr(period, std::to_string(period_ns));
  } else if (err == EACCES || err == EPERM) {
    write_attr(period, std::to_string(period_ns));   // retried while udev catches up
  } else if (err != 0) {
    throw HardwareError(write_error(period, std::to_string(period_ns), err));
  }
  write_attr(dir / "duty_cycle", std::to_string(duty_ns));
  write_attr(dir / "polarity", "inversed");
  write_attr(dir / "enable", "1");
  running_ = true;
}

void SysfsPwm::stop() {
  // Also disables a channel left enabled by a previous (killed) run, if the channel is exported. A channel that is
  // already disabled, or freshly exported (period 0, where the kernel rejects any write), is left alone.
  const fs::path dir = channel_dir();
  const fs::path enable = dir / "enable";
  if (!fs::exists(enable) || read_attr(enable) == "0" || read_attr(dir / "period") == "0") {
    running_ = false;
    return;
  }
  write_attr(enable, "0");
  running_ = false;
}

void SysfsPwm::write_attr(const fs::path& file, const std::string& value) {
  for (;;) {
    const int err = write_(file, value);
    if (err == 0) return;
    if ((err == EACCES || err == EPERM) && std::chrono::steady_clock::now() < perm_deadline_) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
      continue;
    }
    std::string msg = write_error(file, value, err);
    if (err == EACCES || err == EPERM) msg += " (is the user in group gpio and the udev pwm rule installed?)";
    throw HardwareError(msg);
  }
}
}  // namespace scanner
