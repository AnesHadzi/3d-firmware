#pragma once
// The scanner as a machine with two axes. Calibrated once: the turn axis, the tilt axis and how the disc sits on the turn
// axis. It says where to look for the dots, and whether the disc still moves as it did when it was calibrated.
#include <optional>
#include <string>
#include <vector>
#include "turntable/calib_data.hpp"
#include "turntable/pose_solve.hpp"
namespace scanner {
struct Machine {
  Rigid rig_from_axis;           // the turn axis with the arm level
  Rigid disc_on_axis;            // the disc in the axis frame at turn 0
  std::optional<TiltAxis> tilt;  // absent: the arm stays level
};
std::optional<Machine> machine_from(const TurntableCalib& c);   // nullopt: calibrated before the disc's seat was stored
// The disc (rig <- disc) at turn theta and arm angle alpha.
Rigid machine_pose(const Machine& m, double theta_deg, double alpha_deg);
// How the disc sits on the turn axis, from poses at many turns with the arm level (the median of them).
Rigid disc_on_axis(const Rigid& axis_from_rig, const std::vector<Rigid>& poses);

struct MachineSolution { bool ok = false; double theta_deg = 0, alpha_deg = 0, rms_px = 0; Rigid pose; };
// Turn and arm angle from the dots, starting at theta0/alpha0 (the motors). Without a tilt axis alpha stays 0.
MachineSolution solve_machine(const StereoModel& s, const DotTable& table, const std::vector<DotMeas>& meas, const Machine& m,
                              double theta0_deg, double alpha0_deg, const SolveParams& p);

// A station's pose is the full six-value fit of its dots: the disc may lean or shift any way. This only says when it does:
// `measured` against where the calibrated axes put the disc. theta0/alpha0: about where the turn and the arm are.
// Empty: as calibrated.
std::string machine_check(const StereoModel& s, const DotTable& table, const std::vector<DotMeas>& meas, const Machine& m,
                          double theta0_deg, double alpha0_deg, const Rigid& measured, const SolveParams& p);

struct TiltSample { double commanded_deg; Rigid level, tilted; };   // two poses at the same turn
// The line the arm turns about. nullopt: fewer than 3 samples of 2 deg or more.
std::optional<TiltAxis> fit_tilt_axis(const std::vector<TiltSample>& samples);
// The largest distance, over all dots and samples, between the measured dot and the dot turned about the fitted line.
double tilt_fit_error(const DotTable& table, const TiltAxis& axis, const std::vector<TiltSample>& samples);
// false: the arm did not move as commanded, or not about one rigid axis; such a fit is not kept.
bool tilt_axis_usable(const TiltAxis& a);
// The arm angles to calibrate at, from motor.scan_tilts_deg: never further, and never to a side the scan does not go.
// Empty: the scan does not tilt, and the calibration leaves the arm alone.
std::vector<double> tilt_calib_angles(const std::vector<double>& scan_tilts_deg);
}  // namespace scanner
