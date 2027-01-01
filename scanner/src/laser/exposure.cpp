#include "laser/exposure.hpp"
#include <algorithm>
#include <array>
#include <cmath>
namespace scanner {
namespace {
constexpr double kNoises = 5;
constexpr double kStrongCounts = 700, kMaxGain = 4, kShortestUs = 300;
constexpr double kClippedShare = 0.01;   // glints clip at any exposure
constexpr size_t kEnoughLines = 300;
double at_share(std::vector<double> v, double share) {
  const auto k = v.begin() + std::ptrdiff_t(share * double(v.size() - 1));
  std::nth_element(v.begin(), k, v.end());
  return *k;
}
}
Image16 light_limits(const Image16& laser_off, double gain, double least) {
  std::array<uint16_t, 1024> of{};
  for (size_t v = 0; v < of.size(); ++v)
    of[v] = uint16_t(std::ceil(std::max(least, kNoises * std::sqrt(0.5 + 0.11 * gain * std::max(double(v) - kBlackLevel, 0.0)))));
  Image16 out(laser_off.width, laser_off.height);
  for (size_t i = 0; i < out.data.size(); ++i) out.data[i] = of[std::min<size_t>(laser_off.data[i], of.size() - 1)];
  return out;
}
std::optional<ExposureChoice> choose_exposure(const LineLight& bright, const LineLight& dark, double longest_us) {
  const auto clipped = std::count_if(bright.counts.begin(), bright.counts.end(), [](double c) { return c >= kClippedLight; });
  const bool use_bright = bright.counts.size() >= kEnoughLines && double(clipped) <= kClippedShare * double(bright.counts.size());
  const LineLight& l = use_bright ? bright : dark;
  if (l.counts.size() < kEnoughLines) return std::nullopt;
  const double strong = std::max(at_share(l.counts, 0.99), 1.0), unit = l.exposure_us * l.gain;   // the light grows with exposure x gain
  const double want = kStrongCounts / strong * unit;
  ExposureChoice c;
  c.exposure_us = std::round(std::clamp(want, kShortestUs, longest_us) / 100) * 100;
  if (c.exposure_us > longest_us) c.exposure_us = longest_us;
  c.gain = std::round(std::clamp(want / c.exposure_us, 1.0, kMaxGain) * 10) / 10;
  const double times = c.exposure_us * c.gain / unit;
  c.strong = strong * times;
  c.middle = at_share(l.counts, 0.5) * times;
  return c;
}
}
