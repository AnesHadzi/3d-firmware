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
// The arm's angle between two poses at the same turn, before its axis is known: the first real tilt (2 deg or more) sets which
// way is positive (`positive`, zero until then) by its command, later ones get their sign from the poses alone.
double signed_tilt(const Rigid& level, const Rigid& tilted, double commanded_deg, cv::Vec3d& positive);
// The line the arm turns about. The angles come from the poses; commanded_deg only says which way
// is positive. nullopt: fewer than 3 samples where the arm really turned 2 deg or more.
std::optional<TiltAxis> fit_tilt_axis(const std::vector<TiltSample>& samples);
// The largest distance, over all dots and samples, between the measured dot and the dot turned about the fitted line.
double tilt_fit_error(const DotTable& table, const TiltAxis& axis, const std::vector<TiltSample>& samples);
// false: the arm did not move about one rigid axis; such a fit is not kept.
bool tilt_axis_usable(const TiltAxis& a);
// The arm angles to calibrate at: the whole safe range, each end and half of it, alternating: small moves
// stick in the gear. The axis found is a line, so a
// scan may then use any angle.
std::vector<double> tilt_calib_angles(double min_deg, double max_deg);
// How far the arm is from where it was calibrated as level, with its sign, from the measured pose. m.tilt must be there.
double arm_angle(const Machine& m, const Rigid& pose);
// The pose with the arm turned back to level, and the turn axis (axis <- rig) with the arm at alpha.
Rigid without_tilt(const Machine& m, const Rigid& pose);
Rigid turn_axis_at(const Machine& m, double alpha_deg);
}  // namespace scanner
