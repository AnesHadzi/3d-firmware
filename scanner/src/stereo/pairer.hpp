#pragma once
#include <cstdint>
#include <deque>
#include <optional>
#include "camera/frame.hpp"
namespace scanner {
struct PairerStats { int pairs = 0; int dropped0 = 0, dropped1 = 0; int64_t max_abs_dt_ns = 0; };
// Pairs frames from cam0/cam1 whose timestamps differ by <= tolerance. When the queue heads do not match,
// the older head is dropped and counted.
// Each queue holds at most kMaxQueued frames (a stalled camera must not make the other one fill the RAM).
class Pairer {
public:
  explicit Pairer(int64_t tolerance_ns);
  void push(Frame f);                 // f.cam selects the queue
  std::optional<StereoPair> pop();    // next pair if available
  const PairerStats& stats() const { return stats_; }
  void reset();
private:
  static constexpr size_t kMaxQueued = 8;   // per camera: when the other camera stalls, old frames are dropped, not kept
  int64_t tol_; std::deque<Frame> q0_, q1_; PairerStats stats_;
};
}
