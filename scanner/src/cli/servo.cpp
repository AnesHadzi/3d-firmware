#include "cli/servo.hpp"
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <thread>
#include "cli/hardware.hpp"
#include "common/errors.hpp"
#include "io/servo.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
// Write one sysfs attribute; udev changes the group of a freshly exported pwmN/ a moment later, so retry for ~1 s.
bool put(const fs::path& file, const std::string& v) {
  for (int i = 0; i < 50; ++i) {
    std::ofstream out(file);
    if (out && (out << v << std::flush)) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}
std::string get(const fs::path& file) {
  std::ifstream in(file); std::string s; if (in) in >> s; return s;
}
}  // namespace

Servo::Servo(const IoConfig& io) : io_(io) {
  const auto chip = find_pwm_chip_readonly(io.pwm_sysfs, io.pwm_device_suffix);
  if (!chip) throw HardwareError("servo: no PWM chip '" + io.pwm_device_suffix + "' under " + io.pwm_sysfs);
  chip_ = *chip;
  dir_ = chip_ / ("pwm" + std::to_string(io.servo_pwm_channel));
}

void Servo::write_pulse(double pulse_us) {
  const std::string period = std::to_string(std::llround(1e9 / io_.servo_pwm_hz));
  if (get(dir_ / "enable") == "1") {   // running: the servo moves without a glitch
    // Left running at another frequency: the pulse (at most 2.6 ms) fits every allowed period, so it can change now.
    if (get(dir_ / "period") != period && !put(dir_ / "period", period))
      throw HardwareError("servo: cannot write " + (dir_ / "period").string());
    if (!put(dir_ / "duty_cycle", std::to_string(std::llround(pulse_us * 1000.0))))
      throw HardwareError("servo: cannot write " + (dir_ / "duty_cycle").string());
    return;
  }
  // GPIO12 = PWM0_CHAN0, GPIO13 = CHAN1, GPIO19 = CHAN3 (pinctrl function a0).
  if (std::system(("pinctrl set " + std::to_string(io_.servo_gpio) + " a0 > /dev/null 2>&1").c_str()) != 0)
    throw HardwareError("servo: 'pinctrl set " + std::to_string(io_.servo_gpio) + " a0' failed (is pinctrl installed?)");
  if (!fs::is_directory(dir_)) {
    if (!put(chip_ / "export", std::to_string(io_.servo_pwm_channel)))
      throw HardwareError("servo: cannot export PWM channel " + std::to_string(io_.servo_pwm_channel));
    for (int i = 0; i < 100 && !fs::is_directory(dir_); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  // The kernel applies every write: a fresh channel has period 0, so the period goes first.
  if (!put(dir_ / "period", period) ||
      !put(dir_ / "duty_cycle", std::to_string(std::llround(pulse_us * 1000.0))) || !put(dir_ / "enable", "1"))
    throw HardwareError("servo: cannot program " + dir_.string() + " (is the user in group gpio, and is the PWM free?)");
}

void Servo::set_angle(double deg) {
  const double us = servo_pulse_us(io_, deg);
  std::lock_guard<std::mutex> l(m_);
  if (done_ || std::fabs(us - last_us_) < 1.0) return;
  write_pulse(us);
  last_us_ = us;
}

void Servo::finish(double deg) {
  const double us = servo_pulse_us(io_, deg);
  std::lock_guard<std::mutex> l(m_);
  if (done_) return;
  done_ = true;
  write_pulse(us);
  last_us_ = us;
}

void Servo::off() {
  std::lock_guard<std::mutex> l(m_);
  done_ = true;
  if (fs::exists(dir_ / "enable")) put(dir_ / "enable", "0");
  std::system(("pinctrl set " + std::to_string(io_.servo_gpio) + " ip pd > /dev/null 2>&1").c_str());
}
}  // namespace scanner
