#include <cstdio>
#include <string>
#include "cli/commands.hpp"
#include "cli/signals.hpp"
#include "io/motor_board.hpp"
#include "io/motor_update.hpp"
namespace scanner {
// Turns the disc and waits until it has turned. Stop (SIGTERM) sends STOP to the board before the process ends.
int run_move(const Config& cfg, double deg) {
  using namespace std::chrono_literals;
  if (ensure_firmware(cfg.motor.device, cfg.motor.firmware)) std::printf("move: motor board firmware updated\n");
  std::printf("move: turning %.1f deg\n", deg);
  std::fflush(stdout);
  MotorBoard board(cfg.motor.device);
  SignalCleanupScope stop([&] { board.send("STOP"); board.send("OFF"); });
  board.command("MOVE " + std::to_string(deg), 60s);
  board.command("OFF", 2s);   // released: the disc turns freely by hand again
  return kExitOk;
}
}  // namespace scanner
