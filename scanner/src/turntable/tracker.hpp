#pragma once
#include <cstdint>
#include <vector>
#include "geometry/camera_model.hpp"
#include "turntable/dot_detect.hpp"
#include "turntable/pose_solve.hpp"
namespace scanner {
struct TrackParams {
  DotParams dot;
  SolveParams solve;
  int min_dots = 8;              // measurements over both cameras needed for a pose
  double motion_margin_px = 16;  // window half-width beyond the dot's own size: covers the error of the pose prediction
  double full_weight_cos = 0.4;  // dots seen at a cosine below this weigh (cos/this)^2 in the pose
  double min_view_cos = 0.2;     // dots seen at a larger angle than this (cosine) are not looked for
  double area_lo = 0.5, area_hi = 2.2;  // measured blob area / predicted dot area accepted (junk filter: blurred dots measure small)
  int lost_after = 1;            // consecutive frames below min_dots before the lock is dropped (then the next frame searches again; the search keeps the table frame)
  double max_rms_px = 1.0;       // a pose with a larger dot error is not trusted
  double acquire_gate_px = 6;    // blob-to-dot distance accepted while acquiring
  bool find_cam1_turn = false;   // a search whose dots fit each camera but not both: look for a turn of camera 1 (camera_drift.hpp) and go on with it
};
// What one camera saw in one frame (tracking: the dots found in the windows; acquiring: every blob in the image).
struct CamObs {
  std::vector<DotMeas> meas;
  std::vector<DotObs> blobs;
  int windows = 0;
};
// The dots a pose rests on: how many different ones (each counted once, whichever cameras saw it) and the arc of the ring
// they cover (360 minus the largest gap). Dots bunched on one side fix the tilt badly, however many they are.
struct DotCoverage { int dots = 0; double arc_deg = 0; };
DotCoverage dot_coverage(const DotTable& table, const std::vector<DotMeas>& meas);
struct PoseEstimate {
  bool valid = false;          // a pose was found for this frame
  bool acquired = false;       // it came from a fresh search (first frame, or after the dots were lost)
  Rigid pose;                  // rig <- turntable
  AxisPose axis;               // the same against the calibrated axis
  double turn_deg = 0;         // unwrapped turn since the lock began
  double step_deg = 0;         // turn since the previous valid frame; above about 2.5 the dots can be taken for their neighbors (5 deg apart)
  double rms_px = 0;
  int n_used[2] = {0, 0};
  int dots = 0; double arc_deg = 0;   // dot_coverage of the kept measurements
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
  struct AcquireInfo { int blobs0 = 0, blobs1 = 0, paired = 0, ring = 0, matched = 0; };
  AcquireInfo acquire_info() const { return info_; }
  // find_cam1_turn: the last search found the dots in both cameras, but no small turn brings the two together: the cameras have moved.
  bool cameras_apart() const { return cameras_apart_; }
  void reset() { locked_ = false; rebase_ = false; have_theta_ = false; rate_deg_s_ = 0; have_prev_ = false; have_prev2_ = false; lost_ = 0; }
  // Calibration: measure the turn about this axis frame (axis <- rig) from now on; the turn counter restarts at 0.
  // The disc center's offset from the axis (disc frame, from the turntable calibration): a search uses it to pick the
  // quarter turn, see center_offset.hpp.
  void set_center_offset(const cv::Vec2d& mm) { offset_ = mm; }
  // Where the disc probably is (axis turn, deg) before the first search, for a disc without a usable offset: the search
  // takes the quarter turn nearest to it (the disc turned less than 45 deg since).
  void expect_turn(double theta_deg) { have_theta_ = true; theta_last_ = theta_deg; theta_ts_ = 0; rate_deg_s_ = 0; }
  void set_axis(const Rigid& axis_from_rig) { axis_from_rig_ = axis_from_rig; theta_unwrapped_ = theta_start_ = theta_last_ = turn_last_ = 0; }
  const StereoModel& model() const { return m_; }
  const DotTable& table() const { return table_; }
  const TrackParams& params() const { return p_; }
private:
  // expect_deg: where the turn angle should be (after a lost lock: the last angle moved on at the last speed); the four
  // dot positions that look alike (the index dots are all the same size, 90 deg apart) are told apart by it.
  bool label_shifted(const std::vector<DotMeas>& meas, const std::vector<char>& kept) const;
  bool acquire(const CamObs& c0, const CamObs& c1, PoseSolution& sol, std::vector<DotMeas>& meas, bool have_expect, double expect_deg) const;
  bool good(const PoseSolution& s) const { return s.ok && s.n_used[0] + s.n_used[1] >= p_.min_dots && s.rms_px <= p_.max_rms_px; }
  bool acquire_turned(const CamObs& c0, const CamObs& c1, PoseSolution& sol, std::vector<DotMeas>& meas, bool have_expect, double expect_deg);
  StereoModel calibrated_;   // m_ may have camera 1 turned
  mutable std::vector<DotMeas> wide_; mutable Rigid wide_pose_;   // of the last search: the dots as matched with a wide gate
  bool cameras_apart_ = false, apart_before_ = false;
  int failed_searches_ = 0;
  StereoModel m_; DotTable table_; Rigid axis_from_rig_; TrackParams p_;
  double ring_r_ = 87.5, ring_dz_ = -2.5;
  cv::Vec2d offset_{0, 0};
  mutable AcquireInfo info_;
  bool locked_ = false, have_prev_ = false, have_prev2_ = false, rebase_ = false, have_theta_ = false;
  int64_t theta_ts_ = 0; double rate_deg_s_ = 0;   // time of theta_last_ and the turn speed there
  Rigid prev_, prev2_; int64_t prev_ts_ = 0, prev2_ts_ = 0;
  int lost_ = 0; double theta_unwrapped_ = 0, theta_start_ = 0, theta_last_ = 0, turn_last_ = 0;
};
}  // namespace scanner
