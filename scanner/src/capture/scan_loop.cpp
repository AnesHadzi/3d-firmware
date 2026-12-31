#include "capture/scan_loop.hpp"
namespace scanner {
int scan_loop(int stations, const StationSteps& s, int turns) {
  if (s.home)
    if (const int r = s.home()) return r;
  for (int t = 0; t < turns; ++t) {
    if (t > 0 && s.tilt) {
      const int r = s.tilt(t);
      if (r == kSkipTurn) continue;
      if (r == kEndScan) return 0;
      if (r) return r;
    }
    for (int i = 0; i < stations; ++i) {
      const int k = t * stations + i;
      if (const int r = s.pose(k)) return r;
      if (const int r = s.scan(k)) return r;
      if (const int r = s.move(k)) return r;
    }
    if (s.turn_done) s.turn_done(t);
  }
  return 0;
}
}  // namespace scanner
