#pragma once
#include <functional>
namespace scanner {
constexpr int kSkipTurn = -1;   // tilt: leave this turn out
constexpr int kEndScan = -2;    // tilt: no further turns; the scan so far is good
struct StationSteps {
  std::function<int(int)> pose, scan, move;
  std::function<int()> home = {};        // optional, once before the first station; a failure ends the loop
  std::function<int(int)> tilt = {};     // before every further turn (1, 2, ...); a failure ends the loop, or kSkipTurn, kEndScan
  std::function<void(int)> turn_done = {};   // optional, after the last station of a turn
};
// For every turn and every station of it: pose, scan, move (k counts on over the turns). The first non-zero result ends
// the loop and is returned.
int scan_loop(int stations, const StationSteps& s, int turns = 1);
}  // namespace scanner
