#include <iostream>
#include <stdexcept>
#include "cli/commands.hpp"
#include "io/servo.hpp"
#include "cli/servo.hpp"
namespace scanner {
int run_servo(const Config& cfg, bool off, double angle_deg) {
  try {
    Servo servo(cfg.io);
    if (off) {
      servo.off();
      std::cout << "OK   servo off (GPIO" << cfg.io.servo_gpio << " released)\n";
    } else {
      servo.set_angle(angle_deg);
      std::cout << "OK   servo " << angle_deg << " deg = " << servo_pulse_us(cfg.io, angle_deg)
                << " us pulse, 50 Hz on GPIO" << cfg.io.servo_gpio << "\n";
    }
  } catch (const std::invalid_argument& e) {
    std::cerr << "scanner: servo: " << e.what() << "\n";
    return kExitUsage;
  } catch (const std::exception& e) {
    std::cerr << "scanner: " << e.what() << "\n";
    return kExitFail;
  }
  return kExitOk;
}
}  // namespace scanner
