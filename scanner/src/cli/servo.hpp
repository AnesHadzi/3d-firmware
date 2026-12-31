#pragma once
#include <filesystem>
#include <mutex>
#include "common/config.hpp"
namespace scanner {
// Hobby servo on one RP1 hardware PWM channel (io.servo_pwm_hz). The first set_angle() switches the GPIO to PWM (pinctrl, no
// overlay), exports the channel and starts the pulses; later calls only change the duty, so the servo moves smoothly.
// The pulses keep running when the object is destroyed (the servo holds); finish() / off() stop them. Thread-safe:
// a Stop may call finish() while the frame loop is inside set_angle().
class Servo {
public:
  explicit Servo(const IoConfig& io);     // throws HardwareError if the PWM chip is missing
  void set_angle(double deg);             // throws std::invalid_argument outside 0..servo_range_deg, HardwareError on I/O; no-op after finish()
  void glide_to(double deg);              // move there slowly and wait: a jump shakes the mount and the servo does not come to rest at the same place
  void finish(double deg);                // glide to deg and ignore later set_angle() calls (the end of a scan)
  void off();                             // stop the pulses and release the pin
private:
  void write_pulse(double pulse_us);
  void glide(double pulse_us);   // m_ is held
  IoConfig io_; std::filesystem::path dir_, chip_;
  std::mutex m_; bool done_ = false; double last_us_ = -1;
};
}
