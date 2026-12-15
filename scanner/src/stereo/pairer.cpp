#include "stereo/pairer.hpp"
#include <cstdlib>
namespace scanner {
Pairer::Pairer(int64_t tolerance_ns) : tol_(tolerance_ns) {}

void Pairer::push(Frame f) {
  const bool first = f.cam == 0;
  auto& q = first ? q0_ : q1_;
  q.push_back(std::move(f));
  if (q.size() > kMaxQueued) {
    q.pop_front();
    ++(first ? stats_.dropped0 : stats_.dropped1);
  }
}

std::optional<StereoPair> Pairer::pop() {
  while (!q0_.empty() && !q1_.empty()) {
    const int64_t dt = q1_.front().ts_ns - q0_.front().ts_ns;
    const int64_t adt = dt < 0 ? -dt : dt;
    if (adt <= tol_) {
      StereoPair p{std::move(q0_.front()), std::move(q1_.front())};
      q0_.pop_front(); q1_.pop_front();
      ++stats_.pairs;
      if (adt > stats_.max_abs_dt_ns) stats_.max_abs_dt_ns = adt;
      return p;
    }
    // Heads do not match: the older one can never be paired (its partner was lost).
    if (dt > 0) { q0_.pop_front(); ++stats_.dropped0; }
    else { q1_.pop_front(); ++stats_.dropped1; }
  }
  return std::nullopt;
}

void Pairer::reset() {
  q0_.clear(); q1_.clear(); stats_ = PairerStats{};
}
}  // namespace scanner
