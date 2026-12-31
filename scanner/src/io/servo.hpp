#pragma once
#include <vector>
#include "common/config.hpp"
namespace scanner {
// Pulse width (us) for an angle: linear from servo_pulse_min_us at 0 deg to servo_pulse_max_us at servo_range_deg.
// Throws std::invalid_argument outside 0..servo_range_deg.
double servo_pulse_us(const IoConfig& io, double angle_deg);
// Sweep angle t seconds after the start: a triangle wave around servo_center_deg, starting at start_deg (inside the sweep)
// going up. After every full cycle it is at start_deg again.
double servo_sweep_angle(const IoConfig& io, double t_s, double start_deg);
// Probe angle t seconds after the start: one full cycle of the sweep from the center back to the center, then held there.
double servo_probe_angle(const IoConfig& io, double t_s);
// How long one station of a scan sweeps: servo_scan_cycles full cycles of io's sweep.
double servo_scan_seconds(const IoConfig& io);
// io with the sweep limited to the angles where the object was seen, plus margin_deg on each side, never outside the
// full sweep. The center of io stays inside, so the sweep can start and end there without a jump. The speed stays, so the period shrinks with the range. Nothing seen: io unchanged.
IoConfig servo_narrowed(const IoConfig& io, const std::vector<double>& seen_deg, double margin_deg);
}
