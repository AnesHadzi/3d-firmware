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
}  // namespace scanner
