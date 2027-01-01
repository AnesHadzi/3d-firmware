#include <cmath>
#include <iostream>
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
namespace scanner {
int run_check_calib(const Config& cfg) {
  if (std::abs(tilt_position(cfg)) >= 0.5) { std::cerr << "scanner: check-calib: the arm is tilted: press Home first\n"; return kExitFail; }
  return run_pose(cfg);   // the first pose of a level disc says and keeps it all
}
}  // namespace scanner
