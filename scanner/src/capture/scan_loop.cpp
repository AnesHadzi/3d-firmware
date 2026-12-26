#include "capture/scan_loop.hpp"
namespace scanner {
int scan_loop(int stations, const StationSteps& s) {
  if (s.home)
    if (const int r = s.home()) return r;
  for (int k = 0; k < stations; ++k) {
    if (const int r = s.pose(k)) return r;
    if (const int r = s.scan(k)) return r;
    if (s.check) s.check(k);
    if (const int r = s.move(k)) return r;
  }
  return 0;
}
}  // namespace scanner
