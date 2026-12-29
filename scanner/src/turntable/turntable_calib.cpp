#include "turntable/turntable_calib.hpp"
#include "turntable/camera_drift.hpp"
#include "turntable/center_offset.hpp"
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <ctime>
#include <opencv2/calib3d.hpp>
#include "common/errors.hpp"
#include "turntable/circle.hpp"
#include "turntable/machine.hpp"
#include "turntable/pose_measure.hpp"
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

// A frame's starting pose from 3D: the dots both cameras saw are triangulated and the CAD table is laid onto them.
// The tracker's pose (one pose fitted to the CAD table's pixels) can sit far enough off that the rounds below settle
// on a wrong table and pose pair. false with too few pairs: the tracker's pose then stays.
bool pose_from_pairs(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, Rigid& pose) {
  std::vector<cv::Point2d> px[2];
  std::vector<cv::Vec3d> cad;
  for (const DotMeas& a : meas) {
    if (a.cam != 0) continue;
    for (const DotMeas& b : meas)
      if (b.cam == 1 && b.idx == a.idx) { px[0].push_back({a.u, a.v}); px[1].push_back({b.u, b.v}); cad.push_back(table.dots[size_t(a.idx)].X); break; }
  }
  if (cad.size() < 6) return false;
  std::vector<cv::Point2d> n0, n1;
  cv::undistortPoints(px[0], n0, m.cam0.K, m.cam0.dist);
  cv::undistortPoints(px[1], n1, m.cam1.K, m.cam1.dist);
  const cv::Matx34d P0(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0);
  const cv::Matx34d P1(m.R(0, 0), m.R(0, 1), m.R(0, 2), m.T[0], m.R(1, 0), m.R(1, 1), m.R(1, 2), m.T[1], m.R(2, 0), m.R(2, 1), m.R(2, 2), m.T[2]);
  cv::Mat H;
  cv::triangulatePoints(P0, P1, n0, n1, H);
  H.convertTo(H, CV_64F);
  std::vector<cv::Vec3d> seen(cad.size());
  cv::Vec3d ms(0, 0, 0), mc(0, 0, 0);
  for (size_t i = 0; i < cad.size(); ++i) {
    const int c = int(i);
    seen[i] = cv::Vec3d(H.at<double>(0, c), H.at<double>(1, c), H.at<double>(2, c)) * (1 / H.at<double>(3, c));
    ms += seen[i]; mc += cad[i];
  }
  ms *= 1.0 / double(cad.size()); mc *= 1.0 / double(cad.size());
  cv::Matx33d cov = cv::Matx33d::zeros();
  for (size_t i = 0; i < cad.size(); ++i) cov += (seen[i] - ms) * (cad[i] - mc).t();
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(cov), w, u, vt);
  if (cv::determinant(u * vt) < 0) u.col(2) *= -1;   // a rotation, not a mirror image
  const cv::Matx33d R(cv::Mat(u * vt));
  pose = Rigid{R, ms - R * mc};
  return true;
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
  for (size_t k = 0; k < K; ++k) {
    poses[k] = rec_[k].pose;
    pose_from_pairs(m_, table, rec_[k].meas, poses[k]);
  }
  SolveParams sp = p_.solve;

  std::vector<std::vector<DotMeas>> cm(K);
  for (size_t k = 0; k < K; ++k) cm[k] = rec_[k].meas;
  // The table into its own frame: plane of the ring -> z, circle center -> axis, dot 0 -> x.
  auto own_frame = [&] {
    std::vector<cv::Vec3d> P;
    for (const auto& d : table.dots) P.push_back(d.X);
    Circle3 ring;
    if (!fit_circle(P, ring)) throw CalibError("turntable-calib: no circle through the dot positions");
    const cv::Vec3d center = ring.c, nrm = ring.n[2] < 0 ? -ring.n : ring.n;   // the table's own z points up
    cv::Vec3d x0 = P[0] - center;
    x0 -= x0.dot(nrm) * nrm;
    const cv::Vec3d xn = x0 * (1 / cv::norm(x0)), yn = nrm.cross(xn);
    const Rigid G = rigid_from_columns(xn, yn, nrm, center - g_.ring_z_mm * nrm);   // old <- new
    const Rigid Gi = G.inverse();
    for (auto& d : table.dots) { d.X = Gi * d.X; d.n = Gi.R * d.n; }
    for (auto& T : poses) T = T * G;
  };
  StereoModel m = m_;
  auto fit_poses = [&] {
    for (size_t k = 0; k < K; ++k) {
      PoseSolution s = solve_pose(m, table, cm[k], poses[k], sp);
      if (s.ok) poses[k] = s.pose;
    }
  };
  for (int round = 0; round < 9; ++round) {
    // (a) dot positions from all sightings
    std::vector<std::vector<Sight>> by_dot(N);
    for (size_t k = 0; k < K; ++k)
      for (const DotMeas& d : cm[k]) by_dot[size_t(d.idx)].push_back({int(k), d.cam, d.u, d.v});
    for (size_t i = 0; i < N; ++i) fit_dot(m_, poses, by_dot[i], table.dots[i]);
    own_frame();   // (b)
    fit_poses();   // (c) again with the refined table
  }
  // Then everything at once, with camera 1's turn: the cameras are no longer quite where the camera calibration found them.
  cv::Vec3d cam1_turn(0, 0, 0);
  fit_turn(m_, table, poses, cm, cam1_turn, sp);
  if (cv::norm(cam1_turn) * 180 / CV_PI > kMaxCam1TurnDeg)
    throw CalibError("turntable-calib: the cameras have turned " + std::to_string(cv::norm(cam1_turn) * 180 / CV_PI) + " deg against each other since the camera calibration: run the camera calibration again");
  m = turn_cam1(m_, cam1_turn);
  own_frame();
  fit_poses();
  // quality, axis, wobble
  double sum2 = 0; long n = 0;
  log_.assign(K, {});
  for (size_t k = 0; k < K; ++k) {
    PoseSolution s = solve_pose(m, table, cm[k], poses[k], sp);
    if (!s.ok) continue;
    poses[k] = s.pose;
    DotFrame frame{cm[k], {}};
    for (size_t i = 0; i < cm[k].size() && i < s.kept.size(); ++i) if (s.kept[i]) frame.kept.push_back(cm[k][i]);
    log_[k] = dot_sights(m, table, s.pose, {frame}, sp.rim_samples);
    sum2 += s.rms_px * s.rms_px * (s.n_used[0] + s.n_used[1]); n += s.n_used[0] + s.n_used[1];
  }
  TurntableCalib c;
  c.table = table;
  c.cam1_fitted = true;
  c.cam1_turn = cam1_turn;
  c.frames = int(K);
  c.rms_px = n ? std::sqrt(sum2 / double(n)) : 0;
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
  c.center_offset_mm = center_offset(poses, axis_from_rig);
  // How the disc sits on the axis, and how well "axis + disc" explains every frame: what is left is the turntable's play.
  c.disc_on_axis = disc_on_axis(axis_from_rig, poses);
  const Machine machine{c.rig_from_axis, *c.disc_on_axis, std::nullopt};
  for (const Rigid& T : poses) {
    const PoseMove d = pose_move(machine_pose(machine, axis_pose(axis_from_rig, T).theta_deg, 0), T);
    c.play_deg = std::max(c.play_deg, d.deg);
    c.play_mm = std::max(c.play_mm, d.mm);
  }
  c.date = now_iso();
  if (c.rms_px > 0.6) throw CalibError("turntable-calib: dots fit only to " + std::to_string(c.rms_px) + " px rms: blurred (turn slower, or focus), the camera calibration is off, or the table does not match the disc");
  return c;
}
}  // namespace scanner
