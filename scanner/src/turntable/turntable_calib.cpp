#include "turntable/turntable_calib.hpp"
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <opencv2/calib3d.hpp>
#include "common/errors.hpp"
namespace scanner {
namespace {
std::string now_iso() {
  const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
  localtime_r(&t, &tm);
  char b[40];
  std::strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%S%z", &tm);
  return b;
}
struct Sight { int frame, cam; double u, v; };

// Position of one dot that best explains all its sightings, the poses being fixed (Gauss-Newton on 3 numbers).
// A weak prior on the CAD position (0.5 mm, against 0.1 px of measurement noise) keeps a dot that is seen only
// at a slant or by one camera from drifting along its line of sight.
bool fit_dot(const StereoModel& m, const std::vector<Rigid>& poses, const std::vector<Sight>& sights, TableDot& d) {
  if (sights.size() < 8) return false;
  const cv::Vec3d X0 = d.X;
  constexpr double kPrior = 0.04;   // (sigma_px / sigma_prior_mm)^2 = (0.1 / 0.5)^2
  for (int pass = 0; pass < 2; ++pass) {   // the second pass without the sightings that were far off
    std::vector<char> use(sights.size(), 1);
    for (int it = 0; it < 6; ++it) {
      cv::Matx33d A = cv::Matx33d::zeros();
      cv::Vec3d g(0, 0, 0);
      int n = 0;
      for (size_t k = 0; k < sights.size(); ++k) {
        const Sight& s = sights[k];
        cv::Vec2d q0;
        if (!predict_dot_pixel(m, s.cam, d, poses[size_t(s.frame)], 8, q0)) continue;
        const cv::Vec2d r(s.u - q0[0], s.v - q0[1]);
        if (std::hypot(r[0], r[1]) > (pass == 1 ? 0.8 : 8.0)) continue;   // first pass: a dot printed 0.5 mm off is 4 px off the CAD table
        cv::Vec2d J[3];
        for (int a = 0; a < 3; ++a) {
          TableDot e = d;
          e.X[a] += 1e-3;
          cv::Vec2d q1;
          if (!predict_dot_pixel(m, s.cam, e, poses[size_t(s.frame)], 8, q1)) q1 = q0;
          J[a] = (q1 - q0) * 1e3;
        }
        for (int a = 0; a < 3; ++a) {
          g[a] += J[a].dot(r);
          for (int b = 0; b < 3; ++b) A(a, b) += J[a].dot(J[b]);
        }
        ++n;
      }
      if (n < 8) return false;
      cv::Vec3d dx;
      for (int a = 0; a < 3; ++a) { A(a, a) += kPrior + 1e-9; g[a] += kPrior * (X0[a] - d.X[a]); }
      if (!cv::solve(A, g, dx, cv::DECOMP_CHOLESKY)) return false;
      d.X += dx;
      if (cv::norm(dx) < 1e-5) break;
    }
  }
  return true;
}
}  // namespace


namespace {
// The residual field of one camera: what is left of every measured dot center against the dot predicted from the fitted
// table and pose, as a smooth function of the pixel position (least squares, a little ridge). Invalid when too few
// measurements, or when it would move a dot by more than 2.5 px (then something else is wrong, do not hide it).
ResidualField fit_field(const StereoModel& m, int cam, const DotTable& table, const std::vector<Rigid>& poses,
                        const std::vector<std::vector<DotMeas>>& raw) {
  ResidualField f;
  const CameraModel& c = cam == 0 ? m.cam0 : m.cam1;
  f.cx = c.K(0, 2); f.cy = c.K(1, 2); f.scale = 1000;
  constexpr int N = ResidualField::N;
  cv::Matx<double, N, N> A = cv::Matx<double, N, N>::zeros();
  cv::Vec<double, N> bu = cv::Vec<double, N>::zeros(), bv = cv::Vec<double, N>::zeros();
  int n = 0;
  for (size_t k = 0; k < raw.size(); ++k)
    for (const DotMeas& d : raw[k]) {
      if (d.cam != cam) continue;
      cv::Vec2d q;
      if (!predict_dot_pixel(m, cam, table.dots[size_t(d.idx)], poses[k], 8, q)) continue;
      const double ru = d.u - q[0], rv = d.v - q[1];
      if (std::hypot(ru, rv) > 2.5) continue;
      double b[N];
      ResidualField::basis((d.u - f.cx) / f.scale, (d.v - f.cy) / f.scale, b);
      for (int a = 0; a < N; ++a) {
        bu[a] += b[a] * ru; bv[a] += b[a] * rv;
        for (int e = 0; e < N; ++e) A(a, e) += b[a] * b[e];
      }
      ++n;
    }
  if (n < 200) return f;
  for (int a = 0; a < N; ++a) A(a, a) += 1e-3 * n * 1e-3 + 1e-9;   // ridge: tiny, only against a flat direction
  cv::Vec<double, N> su, sv;
  if (!cv::solve(A, bu, su, cv::DECOMP_CHOLESKY) || !cv::solve(A, bv, sv, cv::DECOMP_CHOLESKY)) return f;
  for (int a = 0; a < N; ++a) { f.cu[a] = su[a]; f.cv[a] = sv[a]; }
  // how far it moves the dots that were measured
  double worst = 0;
  for (const auto& row : raw)
    for (const DotMeas& d : row) {
      if (d.cam != cam) continue;
      double du, dv;
      f.valid = true;
      f.eval(d.u, d.v, du, dv);
      worst = std::max(worst, std::hypot(du, dv));
    }
  f.valid = worst <= 2.5;
  return f;
}
}  // namespace
namespace {
// The CAD table is off by the printing errors (a few tenths of a mm, a pixel or two): track with wider gates.
TrackParams loose(TrackParams p) {
  p.max_rms_px = std::max(p.max_rms_px, 3.0);
  p.solve.reject_px = std::max(p.solve.reject_px, 3.0);
  p.solve.huber_px = std::max(p.solve.huber_px, 1.0);
  return p;
}
}  // namespace
TurntableCalibrator::TurntableCalibrator(const StereoModel& m, const TurntableGeometry& g, const TrackParams& p)
    : m_(m), g_(g), p_(loose(p)), tracker_(m, nominal_table(g), Rigid{}, loose(p)) {}

PoseEstimate TurntableCalibrator::add(const Image16& f0, const Image16& f1, int64_t ts) {
  const bool acq = !tracker_.locked();
  const Rigid pred = tracker_.predict(ts);
  const CamObs o0 = tracker_.observe(0, f0, pred, acq), o1 = tracker_.observe(1, f1, pred, acq);
  PoseEstimate e = tracker_.update(ts, pred, acq, o0, o1);
  if (!e.valid) return e;
  if (!axis_set_ || e.acquired) {   // first lock, or the dots were lost and found again: labels may have shifted, start over
    rec_.clear();
    tracker_.set_axis(e.pose.inverse());
    axis_set_ = true; e.turn_deg = 0; turn_min_ = turn_max_ = 0; last_stored_turn_ = -1e9; since_lock_ = 0;
  }
  ++since_lock_;
  turn_min_ = std::min(turn_min_, e.turn_deg);
  turn_max_ = std::max(turn_max_, e.turn_deg);
  if (since_lock_ > 3 && std::abs(e.turn_deg - last_stored_turn_) >= 1.0) {   // about one record per degree: stops at rest do not pile up
    rec_.push_back({e.pose, e.found});
    last_stored_turn_ = e.turn_deg;
  }
  return e;
}

TurntableCalib TurntableCalibrator::finish(double min_turn_deg, int min_frames) {
  if (int(rec_.size()) < min_frames) throw CalibError("turntable-calib: only " + std::to_string(rec_.size()) + " usable frames (need " + std::to_string(min_frames) + "): are the dots in view of both cameras and lit?");
  if (turn_deg() < min_turn_deg) throw CalibError("turntable-calib: the disc turned only " + std::to_string(int(turn_deg())) + " deg (need " + std::to_string(int(min_turn_deg)) + ")");
  DotTable table = nominal_table(g_);
  const size_t K = rec_.size(), N = table.dots.size();
  std::vector<Rigid> poses(K);
  for (size_t k = 0; k < K; ++k) poses[k] = rec_[k].pose;
  SolveParams sp = p_.solve;

  std::vector<std::vector<DotMeas>> raw(K), cm(K);   // raw measurements, and with the residual field subtracted
  for (size_t k = 0; k < K; ++k) raw[k] = cm[k] = rec_[k].meas;
  ResidualField field[2];
  for (int round = 0; round < 9; ++round) {
    // (a) dot positions from all sightings
    std::vector<std::vector<Sight>> by_dot(N);
    for (size_t k = 0; k < K; ++k)
      for (const DotMeas& d : cm[k]) by_dot[size_t(d.idx)].push_back({int(k), d.cam, d.u, d.v});
    for (size_t i = 0; i < N; ++i) fit_dot(m_, poses, by_dot[i], table.dots[i]);
    // (b) the table into its own frame: plane of the ring -> z, circle center -> axis, dot 0 -> x
    std::vector<cv::Vec3d> P;
    for (const auto& d : table.dots) P.push_back(d.X);
    cv::Vec3d mean(0, 0, 0);
    for (const auto& p : P) mean += p;
    mean *= 1.0 / double(P.size());
    cv::Mat A(int(P.size()), 3, CV_64F);
    for (size_t i = 0; i < P.size(); ++i) for (int a = 0; a < 3; ++a) A.at<double>(int(i), a) = P[i][a] - mean[a];
    cv::SVD svd(A, cv::SVD::FULL_UV);
    cv::Vec3d e1(svd.vt.at<double>(0, 0), svd.vt.at<double>(0, 1), svd.vt.at<double>(0, 2)),
              e2(svd.vt.at<double>(1, 0), svd.vt.at<double>(1, 1), svd.vt.at<double>(1, 2)),
              nrm(svd.vt.at<double>(2, 0), svd.vt.at<double>(2, 1), svd.vt.at<double>(2, 2));
    if (nrm[2] < 0) nrm = -nrm;   // the table's own z points up
    cv::Mat M(int(P.size()), 3, CV_64F), b(int(P.size()), 1, CV_64F);
    for (size_t i = 0; i < P.size(); ++i) {
      const cv::Vec3d d = P[i] - mean;
      const double x = d.dot(e1), y = d.dot(e2);
      M.at<double>(int(i), 0) = 2 * x; M.at<double>(int(i), 1) = 2 * y; M.at<double>(int(i), 2) = 1; b.at<double>(int(i)) = x * x + y * y;
    }
    cv::Mat sol;
    cv::solve(M, b, sol, cv::DECOMP_SVD);
    const cv::Vec3d center = mean + sol.at<double>(0) * e1 + sol.at<double>(1) * e2;
    cv::Vec3d x0 = P[0] - center;
    x0 -= x0.dot(nrm) * nrm;
    const cv::Vec3d xn = x0 * (1 / cv::norm(x0)), yn = nrm.cross(xn);
    const Rigid G = rigid_from_columns(xn, yn, nrm, center - g_.ring_z_mm * nrm);   // old <- new
    const Rigid Gi = G.inverse();
    for (auto& d : table.dots) { d.X = Gi * d.X; d.n = Gi.R * d.n; }
    for (auto& T : poses) T = T * G;
    // (c) poses again with the refined table
    for (size_t k = 0; k < K; ++k) {
      PoseSolution s = solve_pose(m_, table, cm[k], poses[k], sp);
      if (s.ok) poses[k] = s.pose;
    }
    // (d) what the camera model still leaves, as a smooth field over the image; the next round fits on the corrected pixels
    if (round >= 2 && round < 8) {
      for (int ci = 0; ci < 2; ++ci) field[ci] = fit_field(m_, ci, table, poses, raw);
      for (size_t k = 0; k < K; ++k)
        for (size_t i = 0; i < raw[k].size(); ++i) {
          double du, dv;
          field[raw[k][i].cam].eval(raw[k][i].u, raw[k][i].v, du, dv);
          cm[k][i].u = raw[k][i].u - du; cm[k][i].v = raw[k][i].v - dv;
        }
    }
  }
  // quality, axis, wobble
  double sum2 = 0; long n = 0;
  double raw2 = 0; long raw_n = 0;
  for (size_t k = 0; k < K; ++k) {
    PoseSolution s = solve_pose(m_, table, cm[k], poses[k], sp);
    if (!s.ok) continue;
    poses[k] = s.pose;
    sum2 += s.rms_px * s.rms_px * (s.n_used[0] + s.n_used[1]); n += s.n_used[0] + s.n_used[1];
    const PoseSolution r = solve_pose(m_, table, raw[k], poses[k], sp);   // the same frame without the field
    if (r.ok) { raw2 += r.rms_px * r.rms_px * (r.n_used[0] + r.n_used[1]); raw_n += r.n_used[0] + r.n_used[1]; }
  }
  TurntableCalib c;
  c.table = table;
  c.frames = int(K);
  c.rms_px = n ? std::sqrt(sum2 / double(n)) : 0;
  c.rms_raw_px = raw_n ? std::sqrt(raw2 / double(raw_n)) : 0;
  c.field[0] = field[0]; c.field[1] = field[1];
  c.dot_sights.assign(N, 0);
  for (size_t k = 0; k < K; ++k) for (const DotMeas& d : cm[k]) ++c.dot_sights[size_t(d.idx)];
  double rr = 0;
  for (const auto& d : table.dots) rr += std::hypot(d.X[0], d.X[1]);
  c.ring_radius_mm = rr / double(N);
  cv::Vec3d zsum(0, 0, 0), osum(0, 0, 0);
  for (const auto& T : poses) { zsum += T.R * cv::Vec3d(0, 0, 1); osum += T.t; }
  const cv::Vec3d zax = zsum * (1 / cv::norm(zsum)), oax = osum * (1.0 / double(K));
  cv::Vec3d xa = poses[0].R * cv::Vec3d(1, 0, 0);
  xa -= xa.dot(zax) * zax;
  xa = xa * (1 / cv::norm(xa));
  c.rig_from_axis = rigid_from_columns(xa, zax.cross(xa), zax, oax);
  const Rigid axis_from_rig = c.rig_from_axis.inverse();
  double th_prev = 0, th_min = 0, th_max = 0, th_unwrapped = 0, tilt2 = 0, shift2 = 0;
  for (size_t k = 0; k < K; ++k) {
    const AxisPose a = axis_pose(axis_from_rig, poses[k]);
    if (k == 0) th_unwrapped = a.theta_deg;
    else { double d = a.theta_deg - th_prev; while (d > 180) d -= 360; while (d <= -180) d += 360; th_unwrapped += d; }
    th_prev = a.theta_deg;
    if (k == 0) th_min = th_max = th_unwrapped;
    th_min = std::min(th_min, th_unwrapped); th_max = std::max(th_max, th_unwrapped);
    tilt2 += a.tilt_deg * a.tilt_deg;
    shift2 += a.shift_mm[0] * a.shift_mm[0] + a.shift_mm[1] * a.shift_mm[1];
  }
  c.turn_deg = th_max - th_min;
  c.tilt_std_deg = std::sqrt(tilt2 / double(K));
  c.shift_std_mm = std::sqrt(shift2 / double(K));
  c.date = now_iso();
  if (c.rms_px > 0.6) throw CalibError("turntable-calib: dots fit only to " + std::to_string(c.rms_px) + " px rms: blurred (turn slower, or focus) or the table does not match the disc");
  return c;
}
}  // namespace scanner
