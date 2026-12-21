#pragma once
#include <cstdint>
#include <vector>
#include "geometry/camera_model.hpp"
#include "turntable/dot_detect.hpp"
#include "turntable/pose_solve.hpp"
#include "turntable/residual_field.hpp"
namespace scanner {
struct TrackParams {
  DotParams dot;
  SolveParams solve;
  int min_dots = 8;              // measurements over both cameras needed for a pose
  double motion_margin_px = 16;  // window half-width beyond the dot's own size: covers the error of the pose prediction
  double full_weight_cos = 0.7;  // dots seen at a cosine below this weigh (cos/this)^2 in the pose
  double min_view_cos = 0.2;     // dots seen at a larger angle than this (cosine) are not looked for
  double area_lo = 0.5, area_hi = 2.2;  // measured blob area / predicted dot area accepted (junk filter: blurred dots measure small)
  int lost_after = 1;            // consecutive frames below min_dots before the lock is dropped (then the next frame searches again; the search keeps the table frame)
  double max_rms_px = 1.0;       // a pose with a larger dot error is not trusted
  double smooth_s = 0;           // > 0: tilt and shift of the disc are smoothed over about this many seconds (in the disc's own frame) and only the turn is fitted every frame; 0 = all six values every frame (the calibration measures them)
  double acquire_gate_px = 6;    // blob-to-dot distance accepted while acquiring
};
// What one camera saw in one frame (tracking: the dots found in the windows; acquiring: every blob in the image).
struct CamObs {
  std::vector<DotMeas> meas;
  std::vector<DotObs> blobs;
  int windows = 0;
};
struct PoseEstimate {
  bool valid = false;          // a pose was found for this frame
  bool acquired = false;       // it came from a fresh search (first frame, or after the dots were lost)
  Rigid pose;                  // rig <- turntable
  AxisPose axis;               // the same against the calibrated axis
  double turn_deg = 0;         // unwrapped turn since the lock began
  double step_deg = 0;         // turn since the previous valid frame; above about 2.5 the dots can be taken for their neighbors (5 deg apart)
  double rms_px = 0;
  int n_used[2] = {0, 0};
  double sigma_deg = 0;        // 1-sigma uncertainty of the rotation (largest component), from the fit
  std::vector<DotMeas> kept;   // the measurements the pose rests on
  std::vector<DotMeas> found;  // every dot blob matched to a table dot, also those the fit rejected (the calibration refits with them)
};
class TurntableTracker {
public:
  TurntableTracker(const StereoModel& m, const DotTable& table, const Rigid& axis_from_rig, const TrackParams& p = {});
  bool locked() const { return locked_; }
  // Where the turntable probably is at time ts_ns: the last pose moved on at the last speed.
  Rigid predict(int64_t ts_ns) const;
  // Reads one camera's image. Const and free of tracker state: the two cameras run on two threads.
  CamObs observe(int cam, const Image16& img, const Rigid& predicted, bool acquire) const;
  // Combines both cameras into the pose (main thread). `acquire` as given to observe().
  PoseEstimate update(int64_t ts_ns, const Rigid& predicted, bool acquire, const CamObs& c0, const CamObs& c1);
  // What the last search for the turntable found (for the message when it fails): blobs per camera, stereo points, ring inliers.
  struct AcquireInfo { int blobs0 = 0, blobs1 = 0, paired = 0, ring = 0, matched = 0, geo = 0; double ratio_sum = 0; };
  AcquireInfo acquire_info() const { return info_; }
  void reset() { locked_ = false; rebase_ = false; have_theta_ = false; rate_deg_s_ = 0; have_prev_ = false; have_prev2_ = false; lost_ = 0; wob_.valid = false; }
  // Calibration: measure the turn about this axis frame (axis <- rig) from now on; the turn counter restarts at 0.
  // Where the disc probably is (axis turn, deg) before the first search: the four index dots are alike, so a search alone
  // finds the table up to a quarter turn; with an expected angle it takes the quarter turn nearest to it (the disc turned
  // less than 45 deg since). For a new process that measures the disc again after it was turned by hand.
  void expect_turn(double theta_deg) { have_theta_ = true; theta_last_ = theta_deg; theta_ts_ = 0; rate_deg_s_ = 0; }
  void set_axis(const Rigid& axis_from_rig) { axis_from_rig_ = axis_from_rig; theta_unwrapped_ = theta_start_ = theta_last_ = turn_last_ = 0; }
  void set_field(const ResidualField& f0, const ResidualField& f1) { field_[0] = f0; field_[1] = f1; }
  const StereoModel& model() const { return m_; }
  const DotTable& table() const { return table_; }
  const TrackParams& params() const { return p_; }
private:
  // expect_deg: where the turn angle should be (after a lost lock: the last angle moved on at the last speed); the four
  // dot positions that look alike (the index dots are all the same size, 90 deg apart) are told apart by it.
  void smooth_pose_(int64_t ts_ns, bool acq, const std::vector<DotMeas>& meas, PoseSolution& sol);
  bool label_shifted(const std::vector<DotMeas>& meas, const std::vector<char>& kept) const;
  bool acquire(const CamObs& c0, const CamObs& c1, PoseSolution& sol, std::vector<DotMeas>& meas, bool have_expect, double expect_deg) const;
  StereoModel m_; DotTable table_; Rigid axis_from_rig_; TrackParams p_;
  double ring_r_ = 87.5, ring_dz_ = -2.5;
  mutable AcquireInfo info_;
  ResidualField field_[2];
  bool locked_ = false, have_prev_ = false, have_prev2_ = false, rebase_ = false, have_theta_ = false;
  int64_t theta_ts_ = 0; double rate_deg_s_ = 0;   // time of theta_last_ and the turn speed there
  Rigid prev_, prev2_; int64_t prev_ts_ = 0, prev2_ts_ = 0;
  struct Wobble { bool valid = false; int64_t ts = 0; double tx = 0, ty = 0, sx = 0, sy = 0, sz = 0; } wob_;   // smoothed tilt (deg) and shift (mm) in the disc's frame
  int lost_ = 0; double theta_unwrapped_ = 0, theta_start_ = 0, theta_last_ = 0, turn_last_ = 0;
};
}  // namespace scanner
