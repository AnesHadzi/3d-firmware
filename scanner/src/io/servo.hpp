#pragma once
#include <vector>
#include "common/config.hpp"
namespace scanner {
// Pulse width (us) for an angle: linear from servo_pulse_min_us at 0 deg to servo_pulse_max_us at servo_range_deg.
// Throws std::invalid_argument outside 0..servo_range_deg.
double servo_pulse_us(const IoConfig& io, double angle_deg);
// Sweep angle t seconds after the start: a triangle wave around servo_center_deg, starting at the center going up.
double servo_sweep_angle(const IoConfig& io, double t_s);
// Probe angle t seconds after the start: once from the low to the high end of the sweep at the sweep's speed, then held.
// The pass takes half a period.
double servo_probe_angle(const IoConfig& io, double t_s);
// How long one station of a scan sweeps: servo_scan_cycles full cycles of io's sweep.
double servo_scan_seconds(const IoConfig& io);
// io with the sweep limited to the angles where the object was seen, plus margin_deg on each side, never outside the
// full sweep. The speed stays, so the period shrinks with the range. Nothing seen: io unchanged.
IoConfig servo_narrowed(const IoConfig& io, const std::vector<double>& seen_deg, double margin_deg);
}
