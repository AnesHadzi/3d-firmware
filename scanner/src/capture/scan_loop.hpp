#pragma once
#include <functional>
namespace scanner {
struct StationSteps {
  std::function<int(int)> pose, scan, move;
  std::function<void(int)> check = {};   // optional, after the scan and before the move; it cannot end the loop
  std::function<int()> home = {};        // optional, once before the first station; a failure ends the loop
};
// For every station: pose, scan, check, move. The first non-zero result ends the loop and is returned.
int scan_loop(int stations, const StationSteps& s);
}  // namespace scanner
