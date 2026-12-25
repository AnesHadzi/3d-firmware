#include "io/servo.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
namespace scanner {
double servo_pulse_us(const IoConfig& io, double angle_deg) {
  if (!(angle_deg >= 0 && angle_deg <= io.servo_range_deg))
    throw std::invalid_argument("angle must be within 0.." + std::to_string(io.servo_range_deg) + " degrees");
  return io.servo_pulse_min_us + (io.servo_pulse_max_us - io.servo_pulse_min_us) * angle_deg / io.servo_range_deg;
}
double servo_sweep_angle(const IoConfig& io, double t_s) {
  const double ph = std::fmod(t_s / io.servo_sweep_period_s, 1.0);   // 0..1
  const double tri = ph < 0.25 ? 4 * ph : ph < 0.75 ? 2 - 4 * ph : 4 * ph - 4;   // 0 -> 1 -> -1 -> 0
  return io.servo_center_deg + io.servo_sweep_amp_deg * tri;
}
double servo_probe_angle(const IoConfig& io, double t_s) {
  const double share = std::clamp(t_s / (io.servo_sweep_period_s / 2), 0.0, 1.0);
  return io.servo_center_deg + io.servo_sweep_amp_deg * (2 * share - 1);
}
double servo_scan_seconds(const IoConfig& io) { return io.servo_sweep_period_s * io.servo_scan_cycles; }
IoConfig servo_narrowed(const IoConfig& io, const std::vector<double>& seen_deg, double margin_deg) {
  if (seen_deg.empty() || !(io.servo_sweep_amp_deg > 0)) return io;
  const auto [lo_seen, hi_seen] = std::minmax_element(seen_deg.begin(), seen_deg.end());
  const double lo = std::max(*lo_seen - margin_deg, io.servo_center_deg - io.servo_sweep_amp_deg);
  const double hi = std::min(*hi_seen + margin_deg, io.servo_center_deg + io.servo_sweep_amp_deg);
  IoConfig n = io;
  n.servo_center_deg = (lo + hi) / 2;
  n.servo_sweep_amp_deg = (hi - lo) / 2;
  n.servo_sweep_period_s = io.servo_sweep_period_s * n.servo_sweep_amp_deg / io.servo_sweep_amp_deg;
  return n;
}
}
