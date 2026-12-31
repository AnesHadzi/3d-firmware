#pragma once
#include <functional>
#include <optional>
#include <opencv2/core.hpp>
namespace scanner {
// Brings the tilt back to level: the dots say how far the disc is tilted against the calibrated axis (zero where the
// turntable calibration was made). Which way the motor turns that tilt is learned from the moves themselves.
struct TiltHomeResult {
  enum class End {
    Level,        // within the tolerance
    Offset,       // what is left is not along the tilt axis: the motor cannot remove it
    NoDots,       // the dots are not seen, also after the counted return
    NoResponse    // the arm moved, the disc's tilt did not
  };
  End end = End::NoDots;
  double left_deg = 0;   // the disc's tilt at the end
};
using TiltMeasure = std::function<std::optional<cv::Vec2d>()>;   // (tilt_x, tilt_y) in degrees, nothing if the dots are not seen
// counted_deg: where the step count says the arm is. No move is small enough to vanish in the gear's play: a correction
// goes past its goal and comes back, so the arm always arrives from the same side.
TiltHomeResult home_tilt(const TiltMeasure& measure, const std::function<void(double)>& move, double counted_deg,
                         double tolerance_deg = 0.1);

// Brings the arm to an angle with the tilt axis calibrated: the dots then give the arm's angle with its sign, and what is
// off is corrected twice.
struct TiltReach {
  enum class End {
    There,     // within the tolerance
    Near,      // still off after the corrections: angle_deg is where it is
    Blocked,   // the arm turned less than half of what was asked, or the wrong way: do not push on
    NoDots     // the dots are not seen where the arm is now
  };
  End end = End::NoDots;
  double angle_deg = 0;   // the last measured angle
};
// at: the arm's angle now. go: moves the arm to an angle by the count. measure: the arm's angle from the dots. set_count:
// the count takes the measured angle.
TiltReach reach_tilt(double target_deg, double at_deg, const std::function<void(double)>& go,
                     const std::function<std::optional<double>()>& measure, const std::function<void(double)>& set_count,
                     double tolerance_deg = 1);
// How far off a scan's tilt angle may be: the dots measure it anyway, so a quarter of it, at most 5 deg. Never so much that
// the arm could end more than 1 deg outside the safe range.
double scan_tilt_tolerance(double target_deg, double min_deg, double max_deg);
}  // namespace scanner
