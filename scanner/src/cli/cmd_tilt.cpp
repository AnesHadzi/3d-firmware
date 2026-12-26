#include <cmath>
#include <cstdio>
#include <string>
#include "cli/commands.hpp"
#include "cli/signals.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
namespace scanner {
// Tilts by deg and waits. The motor stays on afterwards and holds the arm; Stop ends the move but keeps holding.
int run_tilt(const Config& cfg, double deg, double ratio, double deg_per_s) {
  using namespace std::chrono_literals;
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("tilt: motor board firmware updated\n");
  std::printf("tilt: moving %.1f deg at %g deg/s (gear %g:1)\n", deg, deg_per_s, ratio);
  std::fflush(stdout);
  MotorBoard board(cfg.motor.device);
  SignalCleanupScope stop([&] { board.send("STOP"); });
  board.command("TILT " + std::to_string(deg) + " " + std::to_string(ratio) + " " + std::to_string(deg_per_s),
                std::chrono::seconds(long(std::abs(deg) / deg_per_s) + 30));
  return kExitOk;
}
}  // namespace scanner
