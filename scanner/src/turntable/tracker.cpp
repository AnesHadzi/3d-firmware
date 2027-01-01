#include "turntable/tracker.hpp"
#include "turntable/center_offset.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <opencv2/calib3d.hpp>
#include "geometry/rays.hpp"
#include "turntable/camera_drift.hpp"
#include "turntable/circle.hpp"
namespace scanner {
namespace {
double wrap180(double d) { while (d > 180) d -= 360; while (d <= -180) d += 360; return d; }

// Centroid and area (px^2) of a dot's projected rim: where its blob should be and how big.
bool dot_blob_prediction(const StereoModel& m, int cam, const TableDot& d, const Rigid& T, double& cx, double& cy, double& area) {
  thread_local std::vector<cv::Vec3d> rim;
  constexpr int N = 12;
  dot_rim(d, N, rim);
  const CameraModel& cm = cam == 0 ? m.cam0 : m.cam1;
  const Rigid TC = cam_from_rig(m, cam) * T;
  cv::Vec2d pts[N];
  cx = cy = 0;
  for (int k = 0; k < N; ++k) {
    if (!project_pixel(cm, TC * rim[size_t(k)], pts[k])) return false;
    cx += pts[k][0]; cy += pts[k][1];
  }
  cx /= N; cy /= N;
  double a2 = 0;
  for (int k = 0; k < N; ++k) { const auto& p = pts[k]; const auto& q = pts[(k + 1) % N]; a2 += p[0] * q[1] - q[0] * p[1]; }
  area = std::abs(a2) / 2;
  return true;
}

bool circle_from3(const cv::Vec3d& p0, const cv::Vec3d& p1, const cv::Vec3d& p2, Circle3& out) {
  const cv::Vec3d a = p1 - p0, b = p2 - p0, ab = a.cross(b);
  const double n2 = ab.dot(ab);
  if (n2 < 1e-6) return false;
  const cv::Vec3d c = p0 + (b.cross(ab) * a.dot(a) + ab.cross(a) * b.dot(b)) * (1.0 / (2 * n2));
  out = {c, ab * (1 / std::sqrt(n2)), cv::norm(c - p0)};
  return true;
}
double circle_dist(const Circle3& C, const cv::Vec3d& p) {
  const cv::Vec3d v = p - C.c;
  const double h = C.n.dot(v);
  const cv::Vec3d in = v - h * C.n;
  return std::hypot(h, cv::norm(in) - C.r);
}
}  // namespace

TurntableTracker::TurntableTracker(const StereoModel& m, const DotTable& table, const Rigid& axis_from_rig, const TrackParams& p)
    : calibrated_(m), m_(m), table_(table), axis_from_rig_(axis_from_rig), p_(p) {
  double r = 0, z = 0;
  for (const auto& d : table_.dots) { r += std::hypot(d.X[0], d.X[1]); z += d.X[2]; }
  if (!table_.dots.empty()) { ring_r_ = r / double(table_.dots.size()); ring_dz_ = z / double(table_.dots.size()); }
}

Rigid TurntableTracker::predict(int64_t ts_ns) const {
  if (!have_prev_) return prev_;
  if (!have_prev2_) {   // one pose only: after a loss the turn speed from before is still the best guess
    if (!have_theta_ || rate_deg_s_ == 0) return prev_;
    const double a = std::clamp(rate_deg_s_ * double(ts_ns - prev_ts_) * 1e-9, -10.0, 10.0) * CV_PI / 180;
    return prev_ * Rigid{rot_exp({0, 0, a}), {0, 0, 0}};
  }
  const Rigid step = prev_ * prev2_.inverse();
  const double dt_prev = double(prev_ts_ - prev2_ts_), dt_now = double(ts_ns - prev_ts_);
  if (dt_prev <= 0) return prev_;
  const double s = std::clamp(dt_now / dt_prev, 0.0, 4.0);
  return rigid_pow(step, s) * prev_;
}

CamObs TurntableTracker::observe(int cam, const Image16& img, const Rigid& pred, bool acq) const {
  CamObs o;
  if (acq) { o.blobs = detect_all(img, p_.dot); return o; }
  const double margin = p_.motion_margin_px * (have_prev2_ ? 1.0 : 1.8);   // no speed known yet right after the lock
  const size_t N = table_.dots.size();
  struct Pr { bool ok = false; double cx = 0, cy = 0, area = 0, wv = 1; };
  std::vector<Pr> pr(N);
  for (size_t i = 0; i < N; ++i) {
    const TableDot& d = table_.dots[i];
    const double vc = dot_view_cos(m_, cam, d, pred);
    if (vc <= p_.min_view_cos) continue;
    Pr& q = pr[i];
    q.wv = std::clamp(vc / p_.full_weight_cos, 0.05, 1.0);   // the dots the camera looks at squarely count fully, grazing ones less
    q.wv *= q.wv;
    q.ok = dot_blob_prediction(m_, cam, d, pred, q.cx, q.cy, q.area) && q.area >= 8;
  }
  // One pass over the dots. `capped`: the window may not reach the neighboring dots (their blobs were taken for the
  // dot's own: with the window wide enough for a 2 deg jump only about 20 of 34 dots were found on real images).
  auto pass = [&](bool capped, CamObs& out) {
    out.meas.clear(); out.windows = 0;
    for (size_t i = 0; i < N; ++i) {
      if (!pr[i].ok) continue;
      const double cx = pr[i].cx, cy = pr[i].cy, area = pr[i].area;
      double near = 1e9;
      for (size_t k : {(i + N - 1) % N, (i + 1) % N})
        if (pr[k].ok) near = std::min(near, std::hypot(pr[k].cx - cx, pr[k].cy - cy));
      const double r_dot = std::sqrt(area / CV_PI);
      int half = std::clamp(int(r_dot * 1.25 + margin), 10, 72);
      if (capped && near < 1e8) half = std::max(int(r_dot * 1.25) + 4, std::min(half, int(0.7 * near)));
      ++out.windows;
      DotObs b;
      if (!refine_blob(img, cx, cy, half, p_.dot, b)) continue;
      if (std::hypot(b.u - cx, b.v - cy) > 0.75 * half) continue;   // another dot's blob, or a cut one
      const double ratio = b.area / area;
      if (ratio < p_.area_lo || ratio > p_.area_hi) continue;
      out.meas.push_back({cam, int(i), b.u, b.v, ratio, pr[i].wv});
    }
  };
  pass(true, o);
  if (!have_prev2_ && o.meas.size() * 10 < size_t(o.windows) * 6) {   // right after the lock no speed is known: the disc may have jumped; look wider
    CamObs wide;
    pass(false, wide);
    if (wide.meas.size() > o.meas.size()) o = std::move(wide);
  }
  return o;
}

bool TurntableTracker::acquire(const CamObs& c0, const CamObs& c1, PoseSolution& out, std::vector<DotMeas>& meas, bool have_expect, double expect_deg) const {
  info_ = {int(c0.blobs.size()), int(c1.blobs.size())};
  wide_.clear();
  if (c0.blobs.size() < 4 || c1.blobs.size() < 4) return false;
  // 1. Stereo points: pair the blobs of the two cameras by the smallest ray gap.
  auto dirs = [&](const CameraModel& cm, const std::vector<DotObs>& bl) {
    std::vector<cv::Point2d> px;
    for (const auto& b : bl) px.emplace_back(b.u, b.v);
    return pixel_dirs(cm, px);
  };
  const auto d0 = dirs(m_.cam0, c0.blobs), d1 = dirs(m_.cam1, c1.blobs);
  const size_t n0 = d0.size(), n1 = d1.size();
  std::vector<double> gap(n0 * n1, 1e9);
  std::vector<cv::Vec3d> X(n0 * n1);
  for (size_t i = 0; i < n0; ++i)
    for (size_t j = 0; j < n1; ++j)
      if (auto t = triangulate_midpoint(cam0_ray(d0[i]), cam1_ray(m_, d1[j])))
        if (t->gap_mm < 2.0 && t->X[2] > 100 && t->X[2] < 900) { gap[i * n1 + j] = t->gap_mm; X[i * n1 + j] = t->X; }
  std::vector<cv::Vec3d> P;
  for (size_t i = 0; i < n0; ++i) {
    size_t bj = n1; double bg = 1e9;
    for (size_t j = 0; j < n1; ++j) if (gap[i * n1 + j] < bg) { bg = gap[i * n1 + j]; bj = j; }
    if (bj == n1) continue;
    size_t bi = n0; double bg2 = 1e9;
    for (size_t k = 0; k < n0; ++k) if (gap[k * n1 + bj] < bg2) { bg2 = gap[k * n1 + bj]; bi = k; }
    if (bi == i) P.push_back(X[i * n1 + bj]);   // mutual best
  }
  info_.paired = int(P.size());
  if (P.size() < 6) return false;
  // 2. The ring: RANSAC over 3-point circles of about the known radius, then a least-squares circle on the inliers.
  std::mt19937 rng(12345);
  std::uniform_int_distribution<size_t> pick(0, P.size() - 1);
  Circle3 best{}; size_t best_n = 0;
  for (int it = 0; it < 400; ++it) {
    const size_t a = pick(rng), b = pick(rng), c = pick(rng);
    if (a == b || b == c || a == c) continue;
    Circle3 C;
    if (!circle_from3(P[a], P[b], P[c], C) || std::abs(C.r - ring_r_) > 6) continue;
    size_t n = 0;
    for (const auto& p : P) if (circle_dist(C, p) < 1.5) ++n;
    if (n > best_n) { best_n = n; best = C; }
  }
  info_.ring = int(best_n);
  if (best_n < 6) return false;
  std::vector<cv::Vec3d> in;
  for (const auto& p : P) if (circle_dist(best, p) < 1.5) in.push_back(p);
  Circle3 C;
  if (!fit_circle(in, C) || std::abs(C.r - ring_r_) > 4) return false;
  if (C.n.dot(-C.c) < 0) C.n = -C.n;   // up = toward the cameras
  // 3. Pose guess up to the turn about the axis; try every dot position as dot 0.
  cv::Vec3d ex = C.n.cross(cv::Vec3d(0, 1, 0));
  if (cv::norm(ex) < 0.2) ex = C.n.cross(cv::Vec3d(1, 0, 0));
  ex = ex * (1 / cv::norm(ex));
  const int N = int(table_.dots.size());
  // The dots sit on a grid of 5 deg: where that grid is on the fitted ring (its phase, from the 3D dot centers, a few
  // tenths of a degree) decides how far each hypothesis is off the real pose. A pose that is up to 2.5 deg (29 px)
  // from every hypothesis matches few dots and its score is noise.
  double ps = 0, pc = 0;
  {
    const cv::Vec3d ey = C.n.cross(ex);
    for (const auto& p : in) {
      const cv::Vec3d d = p - C.c;
      const double a = std::atan2(d.dot(ey), d.dot(ex));
      pc += std::cos(N * a); ps += std::sin(N * a);
    }
  }
  const double phase = std::atan2(ps, pc) / N;
  const Rigid T0 = rigid_from_columns(ex, C.n.cross(ex), C.n, C.c - ring_dz_ * C.n) * Rigid{rot_exp({0, 0, phase}), {0, 0, 0}};
  // The ring fit puts the pose off by up to about 20 px (blob centroids against the calibrated dot centers, a mm of
  // ring radius): the hypotheses are scored with a wide gate and the pose is then walked in by gates of 18, 9, 4.5, 2.5 px.
  const double gate = std::max(p_.acquire_gate_px, 18.0);
  auto blob_assign = [&](const Rigid& T, double g, std::vector<DotMeas>& meas, bool score_only, double& score) {
    meas.clear(); score = 0;
    struct Hit { int cam, i, j; double ratio; bool large; };
    std::vector<Hit> hits;
    for (int cam = 0; cam < 2; ++cam) {
      const auto& bl = cam == 0 ? c0.blobs : c1.blobs;
      for (int i = 0; i < N; ++i) {
        const TableDot& d = table_.dots[size_t(i)];
        if (!dot_faces_camera(m_, cam, d, T, p_.min_view_cos)) continue;
        double cx, cy, area;
        if (!dot_blob_prediction(m_, cam, d, T, cx, cy, area)) continue;
        int bj = -1; double bd = g;
        for (size_t j = 0; j < bl.size(); ++j) {
          const double e = std::hypot(bl[j].u - cx, bl[j].v - cy);
          if (e < bd) { bd = e; bj = int(j); }
        }
        if (bj < 0) continue;
        hits.push_back({cam, i, bj, bl[size_t(bj)].area / area, d.large});
      }
    }
    if (hits.empty()) return;
    // Sizes are judged against the typical blob (blurred dots measure smaller than the CAD area): a large index dot
    // must be about twice the area of the others, a small one about the same.
    std::vector<double> r;
    for (const Hit& h : hits) if (!h.large) r.push_back(h.ratio);
    if (r.empty()) for (const Hit& h : hits) r.push_back(h.ratio);
    std::nth_element(r.begin(), r.begin() + r.size() / 2, r.end());
    const double med = r[r.size() / 2];
    const double large_rel = std::pow(2.75 / 2.0, 2);
    for (const Hit& h : hits) {
      const double rel = h.ratio / med / (h.large ? large_rel : 1.0);
      const bool size_ok = rel > 0.6 && rel < 1.65;
      score += size_ok ? (h.large ? 3.0 : 1.0) : -1.0;
      if (!score_only) {
        const auto& b = (h.cam == 0 ? c0.blobs : c1.blobs)[size_t(h.j)];
        meas.push_back({h.cam, h.i, b.u, b.v});
      }
    }
  };
  double best_score = -1e9; int best_h = 0;
  std::vector<DotMeas> scratch;
  for (int h = 0; h < N; ++h) {
    const Rigid Th = T0 * Rigid{rot_exp({0, 0, 2 * CV_PI * h / N}), {0, 0, 0}};
    double sc;
    blob_assign(Th, gate, scratch, true, sc);
    if (sc > best_score) { best_score = sc; best_h = h; }
  }
  Rigid T = T0 * Rigid{rot_exp({0, 0, 2 * CV_PI * best_h / N}), {0, 0, 0}};
  // 4. Refine: assign blobs within the gate, solve, tighten the gate, repeat (the dots are 5 deg = 59 px apart, so a
  //    gate far below that cannot take a neighbor).
  SolveParams sp = p_.solve;
  double sc;
  auto refine = [&] {
    for (double g : {gate, 9.0, 4.5, 2.5}) {
      blob_assign(T, g, meas, false, sc);
      info_.matched = int(meas.size());
      if (meas.size() < size_t(p_.min_dots)) return false;
      if (g >= 9) { wide_ = meas; wide_pose_ = T; }
      sp.reject_px = std::max(p_.solve.reject_px, g * 0.9);
      PoseSolution s = solve_pose(m_, table_, meas, T, sp);
      if (!s.ok) return false;
      T = s.pose;
      out = std::move(s);   // out.kept / out.resid are aligned with `meas`
    }
    return true;
  };
  if (!refine()) return false;
  // The index dots are all the same size, so the dots alone give the table only up to a quarter turn. Which one: from the
  // disc's offset when it is set (the direction in which the disc center is off the axis, minus the same direction in
  // the disc frame, is the turn), otherwise the one nearest the expected angle (the motor's step, or after a lost lock the
  // last angle moved on at the last speed). Either has the last word over how well a quarter turn's dots score.
  const bool by_offset = cv::norm(offset_) >= kMinCenterOffsetMm;
  if (by_offset || have_expect) {
    const AxisPose a = axis_pose(axis_from_rig_, T);
    const double turn = by_offset ? (std::atan2(a.shift_mm[1], a.shift_mm[0]) - std::atan2(offset_[1], offset_[0])) * 180 / CV_PI
                                  : expect_deg;
    const int q = int(std::lround(std::remainder(turn - a.theta_deg, 360.0) / 90));
    if (q != 0) {
      T = T * Rigid{rot_exp({0, 0, q * CV_PI / 2}), {0, 0, 0}};
      if (!refine()) return false;
    }
  }
  return true;
}

// After a search that gave no good pose. One camera turned a little (a bump, a pulled cable) leaves every dot in place for each
// camera alone, but the two no longer agree: 0.1 deg is 1.2 px, more than a pose may have. A turn about the line between the
// cameras also parts the rays that should meet, and the ring is not found at all: such turns are tried one after the other.
bool TurntableTracker::acquire_turned(const CamObs& c0, const CamObs& c1, PoseSolution& sol, std::vector<DotMeas>& meas, bool have_expect, double expect_deg) {
  cameras_apart_ = false;
  if (c0.blobs.size() < 8 || c1.blobs.size() < 8) return false;
  SolveParams sp = p_.solve;
  sp.reject_px = std::max(sp.reject_px, 3.0);
  auto fits_alone = [&](const std::vector<DotMeas>& seen, const Rigid& start) {
    constexpr double kAloneRmsPx = 0.6;
    constexpr int kAloneDots = 10;
    for (int cam = 0; cam < 2; ++cam) {
      std::vector<DotMeas> one;
      for (const DotMeas& d : seen) if (d.cam == cam) one.push_back(d);
      if (int(one.size()) < kAloneDots) return false;
      const PoseSolution s = solve_pose(calibrated_, table_, one, start, sp);
      if (!s.ok || s.n_used[cam] < kAloneDots || s.rms_px > kAloneRmsPx) return false;
    }
    return true;
  };
  const StereoModel was = m_;
  const AcquireInfo first = info_;
  const cv::Vec3d between = cv::normalize(calibrated_.T);
  bool apart = false;
  // The first round takes the search just done. The others cost a search each: not for every picture without dots.
  const bool all = failed_searches_++ % 10 == 0;
  for (int k = 0; k <= 50; ++k) {   // 0, 0.02, -0.02, 0.04, ... to kMaxCam1TurnDeg; with steps of 0.05 some turns are missed
    const double deg = (k + 1) / 2 * (k % 2 ? 0.02 : -0.02);
    if (k > 0) {
      if (!all) break;
      m_ = turn_cam1(calibrated_, between * (deg * CV_PI / 180));
      acquire(c0, c1, sol, meas, have_expect, expect_deg);
    }
    if (wide_.size() < size_t(p_.min_dots)) continue;
    const std::vector<DotMeas> seen = wide_;   // the next search writes wide_
    const Rigid start = wide_pose_;
    const StationFit f = fit_station(calibrated_, table_, seen, start, sp);
    if (f.ok && f.rms_px <= p_.max_rms_px) {
      m_ = turn_cam1(calibrated_, f.cam1_turn);
      if (acquire(c0, c1, sol, meas, have_expect, expect_deg) && good(sol)) { failed_searches_ = 0; return true; }
    }
    apart = apart || fits_alone(seen, start);
  }
  m_ = was;
  info_ = first;
  cameras_apart_ = apart || (!all && apart_before_);
  apart_before_ = cameras_apart_;
  return false;
}

// Every dot has a predicted blob size, the index dots (every 18th) a larger one. When the blobs sit on the dots the
// table says are of another size (a large blob on a small dot and a small blob on a large one) the labels are shifted by
// a dot or more: the sizes are the only thing that tells the dots apart. On real images (large dots 0.88 of the
// predicted area, small ones 0.67 to 0.92) a shift shows as large/small ratios of about 1.55 and 0.45 against the median.
bool TurntableTracker::label_shifted(const std::vector<DotMeas>& meas, const std::vector<char>& kept) const {
  std::vector<double> small;
  for (size_t i = 0; i < meas.size() && i < kept.size(); ++i)
    if (kept[i] && !table_.dots[size_t(meas[i].idx)].large) small.push_back(meas[i].ratio);
  if (small.size() < 6) return false;
  std::nth_element(small.begin(), small.begin() + small.size() / 2, small.end());
  const double med = small[small.size() / 2];
  if (!(med > 0)) return false;
  int bad_large = 0, bad_small = 0;
  for (size_t i = 0; i < meas.size() && i < kept.size(); ++i) {
    if (!kept[i]) continue;
    const double rel = meas[i].ratio / med;
    if (table_.dots[size_t(meas[i].idx)].large) bad_large += rel < 0.65;
    else bad_small += rel > 1.4;
  }
  return bad_large >= 1 && bad_small >= 1;
}

DotCoverage dot_coverage(const DotTable& table, const std::vector<DotMeas>& meas) {
  std::vector<int> idx;
  for (const DotMeas& m : meas) idx.push_back(m.idx);
  std::sort(idx.begin(), idx.end());
  idx.erase(std::unique(idx.begin(), idx.end()), idx.end());
  std::vector<double> a;
  for (int i : idx) { const cv::Vec3d& X = table.dots[size_t(i)].X; a.push_back(std::atan2(X[1], X[0]) * 180 / CV_PI); }
  DotCoverage c;
  c.dots = int(a.size());
  if (a.size() < 2) return c;
  std::sort(a.begin(), a.end());
  double gap = a.front() + 360 - a.back();
  for (size_t i = 1; i < a.size(); ++i) gap = std::max(gap, a[i] - a[i - 1]);
  c.arc_deg = 360 - gap;
  return c;
}

PoseEstimate TurntableTracker::update(int64_t ts_ns, const Rigid& predicted, bool acq, const CamObs& c0, const CamObs& c1) {
  PoseEstimate e;
  PoseSolution sol;
  std::vector<DotMeas> meas;
  auto fail = [&]() {
    if (locked_ && ++lost_ >= p_.lost_after) locked_ = false;
    return e;
  };
  if (acq) {
    double expect = theta_last_;
    if (have_theta_) expect += std::clamp(rate_deg_s_ * double(ts_ns - theta_ts_) * 1e-9, -40.0, 40.0);
    const bool got = acquire(c0, c1, sol, meas, have_theta_, expect);
    // Above this the cameras may have turned although the pose passes: the fit has then dropped the dots that do not suit it.
    constexpr double kSuspectRmsPx = 0.5;   // 0.25 to 0.3 with the cameras as calibrated
    if (got && good(sol) && !(p_.find_cam1_turn && sol.rms_px > kSuspectRmsPx)) cameras_apart_ = false;
    else if (p_.find_cam1_turn) {
      const PoseSolution plain = sol;
      const std::vector<DotMeas> plain_meas = meas;
      if (!acquire_turned(c0, c1, sol, meas, have_theta_, expect)) {
        if (!got || !good(plain)) return fail();
        sol = plain; meas = plain_meas; cameras_apart_ = false;
      }
    } else if (!got) return fail();
    e.acquired = true;
  } else {
    meas = c0.meas;
    meas.insert(meas.end(), c1.meas.begin(), c1.meas.end());
    if (meas.size() < size_t(p_.min_dots)) return fail();
    sol = solve_pose(m_, table_, meas, predicted, p_.solve);
  }
  if (!good(sol)) return fail();
  if (!acq && label_shifted(meas, sol.kept)) {   // the dots were taken for their neighbors (a jump of 5 deg or more): search again
    locked_ = false; lost_ = 0;
    return e;
  }
  e.valid = true;
  e.pose = sol.pose;
  e.rms_px = sol.rms_px;
  e.n_used[0] = sol.n_used[0]; e.n_used[1] = sol.n_used[1];
  e.axis = axis_pose(axis_from_rig_, sol.pose);
  // The turn counter. A first lock starts it; a lock found again after a loss goes on from where it was (acquire() chose
  // the table position nearest to the expected angle, so the table frame is the same); the first tracked frame after a
  // first lock restarts it, because the search fits fewer dots with wider gates and is the less exact one.
  const bool continuing = e.acquired && have_theta_;
  if (continuing) {
    theta_unwrapped_ += wrap180(e.axis.theta_deg - theta_last_);
    have_prev_ = have_prev2_ = false;
    rebase_ = false;
  } else if (e.acquired) {
    theta_unwrapped_ = theta_start_ = e.axis.theta_deg;
    have_prev_ = have_prev2_ = false;
    rebase_ = true;
  } else if (rebase_) {
    theta_unwrapped_ = theta_start_ = e.axis.theta_deg; turn_last_ = 0;
    rebase_ = false;
  } else {
    theta_unwrapped_ += wrap180(e.axis.theta_deg - theta_last_);
  }
  if (!e.acquired && have_theta_ && ts_ns > theta_ts_) {   // turn speed (smoothed): where to expect the angle after a loss
    const double r = wrap180(e.axis.theta_deg - theta_last_) / (double(ts_ns - theta_ts_) * 1e-9);
    rate_deg_s_ = 0.6 * rate_deg_s_ + 0.4 * r;
  }
  theta_last_ = e.axis.theta_deg; theta_ts_ = ts_ns; have_theta_ = true;
  e.turn_deg = theta_unwrapped_ - theta_start_;
  e.step_deg = (!locked_ || e.acquired) ? 0 : e.turn_deg - turn_last_;
  turn_last_ = e.turn_deg;
  double s2 = 0;
  for (int k = 0; k < 3; ++k) s2 = std::max(s2, sol.cov(k, k));
  e.sigma_deg = std::sqrt(s2) * 180 / CV_PI;
  for (size_t i = 0; i < meas.size() && i < sol.kept.size(); ++i) if (sol.kept[i]) e.kept.push_back(meas[i]);
  e.found = meas;
  const DotCoverage cover = dot_coverage(table_, e.kept);
  e.dots = cover.dots; e.arc_deg = cover.arc_deg;
  locked_ = true; lost_ = 0;
  prev2_ = prev_; prev2_ts_ = prev_ts_; have_prev2_ = have_prev_;
  prev_ = sol.pose; prev_ts_ = ts_ns; have_prev_ = true;
  return e;
}
}  // namespace scanner
