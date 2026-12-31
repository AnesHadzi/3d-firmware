#include "turntable/tilt_home.hpp"
#include <algorithm>
#include <cmath>
namespace scanner {
TiltHomeResult home_tilt(const TiltMeasure& measure, const std::function<void(double)>& move, double counted_deg,
                         double tolerance_deg) {
  using End = TiltHomeResult::End;
  constexpr double kApproach = 3;   // past the goal and back: more than the gear's play
  constexpr double kProbe = 5;      // the first move without a useful count
  std::optional<cv::Vec2d> t = measure();
  if (!t) {
    if (std::abs(counted_deg) < 0.05) return {End::NoDots, 0};
    move(-counted_deg);
    counted_deg = 0;
    t = measure();
    if (!t) return {End::NoDots, 0};
  }
  cv::Vec2d gain(0, 0);   // degrees of disc tilt per degree of the motor
  for (int step = 0; step < 6; ++step) {
    const double left = cv::norm(*t);
    if (left < tolerance_deg) return {End::Level, left};
    double d;
    if (cv::norm(gain) == 0) {   // the first move says which way, and how much
      // the count only if the dots bear it out: after a move by hand it is wrong, and the arm must not be driven by it
      const bool believed = std::abs(counted_deg) >= kApproach && std::abs(std::abs(counted_deg) - left) < kProbe;
      d = believed ? -counted_deg : kProbe;
      move(d);
    } else {
      d = std::clamp(-t->dot(gain) / gain.dot(gain), -20.0, 20.0);
      if (std::abs(d) < 0.05) return {End::Offset, left};
      move(d - kApproach);
      move(kApproach);
    }
    const std::optional<cv::Vec2d> after = measure();
    if (!after) return {End::NoDots, left};
    if (std::abs(d) >= kApproach) {
      gain = (*after - *t) * (1 / d);
      if (cv::norm(gain) < 0.3) return {End::NoResponse, cv::norm(*after)};
    }
    t = after;
  }
  return {End::Offset, cv::norm(*t)};
}

TiltReach reach_tilt(double target_deg, double at_deg, const std::function<void(double)>& go,
                     const std::function<std::optional<double>()>& measure, const std::function<void(double)>& set_count,
                     double tolerance_deg) {
  using End = TiltReach::End;
  constexpr int kMoves = 3;          // the move and two corrections
  constexpr double kTelling = 2;     // a smaller move says nothing about a blocked arm
  for (int i = 0; i < kMoves; ++i) {
    go(target_deg);
    const std::optional<double> now = measure();
    if (!now) return {End::NoDots, at_deg};
    set_count(*now);
    const double asked = target_deg - at_deg, moved = *now - at_deg;
    at_deg = *now;
    if (std::abs(target_deg - at_deg) <= tolerance_deg) return {End::There, at_deg};
    if (std::abs(asked) >= kTelling && moved / asked < 0.5) return {End::Blocked, at_deg};
  }
  return {End::Near, at_deg};
}

double scan_tilt_tolerance(double target_deg, double min_deg, double max_deg) {
  const double room = target_deg > 0 ? max_deg - target_deg : target_deg - min_deg;
  return std::min({std::abs(target_deg) / 4, 5.0, std::max(1.0, room)});
}
}  // namespace scanner
