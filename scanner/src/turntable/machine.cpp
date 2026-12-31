#include "turntable/machine.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <opencv2/core.hpp>
#include "turntable/pose_measure.hpp"
namespace scanner {
namespace {
constexpr double kRad = CV_PI / 180;
constexpr double kMaxRmsPx = 1.0;                    // dots that fit the axes worse than this do not fit them
constexpr double kWarnDeg = 0.3, kWarnMm = 0.3;      // the measured pose this far off the axes is reported
constexpr double kMinSampleDeg = 2;                  // a smaller tilt says little about the axis
constexpr double kMaxFitErrorMm = 1.5;               // a tilt fit worse than this is not kept: the axis only says where to look, the dots give the poses

// rig <- rig: the arm turned by deg about its line
Rigid arm(const TiltAxis& t, double deg) {
  const cv::Matx33d R = rot_exp(t.u * (deg * kRad));
  return Rigid{R, t.p - R * t.p};
}
}  // namespace

std::optional<Machine> machine_from(const TurntableCalib& c) {
  if (!c.disc_on_axis) return std::nullopt;
  return Machine{c.rig_from_axis, *c.disc_on_axis, c.tilt_axis};
}

Rigid machine_pose(const Machine& m, double theta_deg, double alpha_deg) {
  const Rigid turned = m.rig_from_axis * Rigid{rot_exp({0, 0, theta_deg * kRad}), {0, 0, 0}} * m.disc_on_axis;
  return m.tilt ? arm(*m.tilt, alpha_deg) * turned : turned;
}

Rigid disc_on_axis(const Rigid& axis_from_rig, const std::vector<Rigid>& poses) {
  std::vector<Rigid> at_zero;
  for (const Rigid& T : poses) {
    const double theta = axis_pose(axis_from_rig, T).theta_deg;
    at_zero.push_back(Rigid{rot_exp({0, 0, -theta * kRad}), {0, 0, 0}} * axis_from_rig * T);
  }
  return median_pose(at_zero);
}

MachineSolution solve_machine(const StereoModel& s, const DotTable& table, const std::vector<DotMeas>& meas, const Machine& m,
                              double theta0_deg, double alpha0_deg, const SolveParams& p) {
  constexpr double kStep = 1e-3;   // numeric derivative, deg
  const int unknowns = m.tilt ? 2 : 1;
  cv::Vec2d x(theta0_deg, m.tilt ? alpha0_deg : 0.0);
  std::vector<char> use(meas.size(), 1);
  auto residual = [&](const cv::Vec2d& at, const DotMeas& d, cv::Vec2d& r) {
    cv::Vec2d px;
    if (!predict_dot_pixel(s, d.cam, table.dots[size_t(d.idx)], machine_pose(m, at[0], at[1]), p.rim_samples, px)) return false;
    r = px - cv::Vec2d(d.u, d.v);
    return true;
  };
  MachineSolution out;
  for (int pass = 0; pass < 2; ++pass) {   // fit, drop what is far off, fit again
    for (int it = 0; it < p.max_iter; ++it) {
      cv::Matx22d A = cv::Matx22d::zeros();
      cv::Vec2d b(0, 0);
      for (size_t i = 0; i < meas.size(); ++i) {
        cv::Vec2d r, moved;
        if (!use[i] || !residual(x, meas[i], r)) continue;
        cv::Matx22d J = cv::Matx22d::zeros();
        for (int k = 0; k < unknowns; ++k) {
          cv::Vec2d at = x;
          at[k] += kStep;
          if (!residual(at, meas[i], moved)) moved = r;
          J(0, k) = (moved[0] - r[0]) / kStep;
          J(1, k) = (moved[1] - r[1]) / kStep;
        }
        const double e = cv::norm(r), w = meas[i].wv * (e > p.huber_px ? p.huber_px / e : 1.0);
        A += w * (J.t() * J);
        b += w * (J.t() * r);
      }
      if (unknowns == 1) A(1, 1) = 1;
      cv::Vec2d dx;
      if (!cv::solve(A, -b, dx, cv::DECOMP_CHOLESKY)) return out;
      x += dx;
      if (cv::norm(dx) < 1e-6) break;
    }
    double sum = 0;
    size_t used = 0;
    for (size_t i = 0; i < meas.size(); ++i) {
      cv::Vec2d r;
      use[i] = residual(x, meas[i], r) && cv::norm(r) <= p.reject_px;
      if (use[i]) { sum += r.dot(r); ++used; }
    }
    if (used < std::max<size_t>(6, meas.size() / 2)) return out;   // a fit to a few dots out of many is no fit
    out.rms_px = std::sqrt(sum / double(used));
  }
  out.ok = true;
  out.theta_deg = x[0];
  out.alpha_deg = x[1];
  out.pose = machine_pose(m, x[0], x[1]);
  return out;
}

std::string machine_check(const StereoModel& s, const DotTable& table, const std::vector<DotMeas>& meas, const Machine& m,
                          double theta0_deg, double alpha0_deg, const Rigid& measured, const SolveParams& p) {
  const MachineSolution fit = solve_machine(s, table, meas, m, theta0_deg, alpha0_deg, p);
  if (!fit.ok || fit.rms_px > kMaxRmsPx) return "the disc leans or has moved far from where the calibrated axes put it (the measured pose is used)";
  const PoseMove d = pose_move(fit.pose, measured);
  if (d.deg <= kWarnDeg && d.mm <= kWarnMm) return "";
  char b[192];
  std::snprintf(b, sizeof b, "the disc leans or has moved %.2f deg, %.2f mm from where the calibrated axes put it (the measured pose is used)", d.deg, d.mm);
  return b;
}

double signed_tilt(const Rigid& level, const Rigid& tilted, double commanded_deg, cv::Vec3d& positive) {
  const cv::Vec3d r = rot_log((tilted * level.inverse()).R);
  const double deg = cv::norm(r) / kRad;
  if (cv::norm(positive) == 0) {
    if (deg >= kMinSampleDeg) positive = r * (commanded_deg > 0 ? 1.0 : -1.0);
    return std::copysign(deg, commanded_deg);
  }
  return std::copysign(deg, r.dot(positive));
}

std::optional<TiltAxis> fit_tilt_axis(const std::vector<TiltSample>& samples) {
  std::vector<Rigid> D;
  std::vector<double> commanded;
  cv::Vec3d sum(0, 0, 0);
  for (const TiltSample& k : samples) {
    const Rigid moved = k.tilted * k.level.inverse();
    if (cv::norm(rot_log(moved.R)) < kMinSampleDeg * kRad || k.commanded_deg == 0) continue;
    D.push_back(moved);
    commanded.push_back(k.commanded_deg);
    sum += rot_log(D.back().R) * (k.commanded_deg > 0 ? 1.0 : -1.0);
  }
  if (D.size() < 3 || cv::norm(sum) < 1e-6) return std::nullopt;
  TiltAxis t;
  t.u = cv::normalize(sum);   // a positive command turns positively about u
  const int n = int(D.size());
  // Every motion keeps the line's points where they are: (I - R) p = t. The last row picks the point nearest the origin.
  cv::Mat A(3 * n + 1, 3, CV_64F), b(3 * n + 1, 1, CV_64F);
  double scale = 0;
  for (int i = 0; i < n; ++i) {
    const double alpha = t.u.dot(rot_log(D[size_t(i)].R));
    scale += alpha / kRad / commanded[size_t(i)];
    const cv::Matx33d E = cv::Matx33d::eye() - rot_exp(t.u * alpha);
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) A.at<double>(3 * i + r, c) = E(r, c);
      b.at<double>(3 * i + r) = D[size_t(i)].t[r];
    }
  }
  for (int c = 0; c < 3; ++c) A.at<double>(3 * n, c) = t.u[c];
  b.at<double>(3 * n) = 0;
  cv::Mat p;
  cv::solve(A, b, p, cv::DECOMP_SVD);
  t.p = cv::Vec3d(p.at<double>(0), p.at<double>(1), p.at<double>(2));
  t.scale = scale / n;
  return t;
}

double tilt_fit_error(const DotTable& table, const TiltAxis& axis, const std::vector<TiltSample>& samples) {
  double worst = 0;
  for (const TiltSample& k : samples) {
    const double deg = axis.u.dot(rot_log((k.tilted * k.level.inverse()).R)) / kRad;
    const Rigid model = arm(axis, deg) * k.level;
    for (const TableDot& d : table.dots) worst = std::max(worst, cv::norm(k.tilted * d.X - model * d.X));
  }
  return worst;
}

bool tilt_axis_usable(const TiltAxis& a) { return a.residual_mm <= kMaxFitErrorMm; }

std::vector<double> tilt_calib_angles(double min_deg, double max_deg) {
  std::vector<double> out;
  for (double part : {1.0, 0.5})
    for (double far : {max_deg, min_deg})
      if (far != 0) out.push_back(far * part);
  return out;
}

double arm_angle(const Machine& m, const Rigid& pose) {
  const double theta = axis_pose(m.rig_from_axis.inverse(), pose).theta_deg;
  const Rigid moved = pose * machine_pose(m, theta, 0).inverse();
  return m.tilt->u.dot(rot_log(moved.R)) / kRad;
}
Rigid without_tilt(const Machine& m, const Rigid& pose) { return arm(*m.tilt, -arm_angle(m, pose)) * pose; }
Rigid turn_axis_at(const Machine& m, double alpha_deg) { return (arm(*m.tilt, alpha_deg) * m.rig_from_axis).inverse(); }
}  // namespace scanner
