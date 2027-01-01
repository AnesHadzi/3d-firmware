#pragma once
#include <optional>
#include <vector>
#include "common/image.hpp"
namespace scanner {
// The cameras' black level (58 to 63 counts measured).
inline constexpr double kBlackLevel = 60;
// How far the light of a pixel must stand above the laser-off picture to be the laser: 5 times the noise there, at least `least`.
// Noise of the IMX296, measured on four scans (gain 1, 1, 3, 4): variance = 0.5 + 0.11 x gain x (counts above black).
Image16 light_limits(const Image16& laser_off, double gain, double least);

// Brightness of the laser line on the object at one exposure and gain: counts above black, room light included (that clips too).
struct LineLight {
  double exposure_us = 0, gain = 1;
  std::vector<double> counts;
};
inline constexpr double kClippedLight = 1023 - kBlackLevel;
struct ExposureChoice {
  double exposure_us = 0, gain = 1;
  double middle = 0, strong = 0;   // what the line on the object will read: median and brightest 1%
};
// One exposure and gain for a whole scan, for an object of one color. The brightest 1% of the line comes to 700 of 1023: overexposed
// lines lose far more points than dim ones. First a longer exposure, up to longest_us, then more gain, up to 4. `bright` is used unless
// it is clipped, then `dark`. nullopt: too little of the object was seen.
std::optional<ExposureChoice> choose_exposure(const LineLight& bright, const LineLight& dark, double longest_us);
}
