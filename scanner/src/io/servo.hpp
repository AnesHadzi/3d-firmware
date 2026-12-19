#pragma once
#include "common/config.hpp"
namespace scanner {
// Pulse width (us) for an angle: linear from servo_pulse_min_us at 0 deg to servo_pulse_max_us at servo_range_deg.
// Throws std::invalid_argument outside 0..servo_range_deg.
double servo_pulse_us(const IoConfig& io, double angle_deg);
// Sweep angle t seconds after the start: a triangle wave around servo_center_deg, starting at the center going up.
double servo_sweep_angle(const IoConfig& io, double t_s);
}
