#pragma once
#include <string>
#include <vector>
#include "geometry/camera_model.hpp"
#include "turntable/calib_data.hpp"
#include "turntable/dot_log.hpp"
#include "turntable/dot_table.hpp"
#include "turntable/rigid.hpp"
#include "turntable/tracker.hpp"
namespace scanner {
// One hand-turned revolution of the empty disc, frame by frame, to a calibrated dot table and axis.
// Feed every stereo pair with add() (any speed up to about 2 deg a frame); finish() when turn_deg() covers a full turn.
//  1. Frames are tracked with the CAD dot table; the pose and the dots found are kept about every degree of turn.
//  2. Every dot's position is fitted from all its sightings (poses fixed), the table is put into its own frame
//     (z = normal of the fitted ring, origin on its center, x through dot 0), the poses are fitted again; twice.
//  3. The mean axis and the wobble around it come from the poses.
class TurntableCalibrator {
public:
  TurntableCalibrator(const StereoModel& m, const TurntableGeometry& g = {}, const TrackParams& p = {});
  PoseEstimate add(const Image16& f0, const Image16& f1, int64_t ts_ns);
  // One frame as add() stores it (the tracker's pose and the dots found): to replay a recorded turn.
  void add_record(const Rigid& pose, std::vector<DotMeas> meas) { rec_.push_back({pose, std::move(meas)}); }
  int frames() const { return int(rec_.size()); }
  double turn_deg() const { return turn_max_ - turn_min_; }
  // Where the disc was at the end of the turn, in the calibrated table's numbering. Filled by finish().
  const Rigid& last_pose() const { return last_pose_; }
  bool tracking() const { return tracker_.locked(); }
  // Throws CalibError when fewer than min_frames frames or less than min_turn_deg were seen, or the result is not usable.
  TurntableCalib finish(double min_turn_deg = 330, int min_frames = 40);
  // Test record: the dots of every stored frame against the result. Filled by finish(), also when it then refuses the result.
  const std::vector<std::vector<DotSight>>& dot_log() const { return log_; }
private:
  struct Rec { Rigid pose; std::vector<DotMeas> meas; };
  StereoModel m_; TurntableGeometry g_; TrackParams p_;
  TurntableTracker tracker_;
  std::vector<Rec> rec_;
  Rigid last_pose_;
  std::vector<std::vector<DotSight>> log_;
  bool axis_set_ = false; double turn_min_ = 0, turn_max_ = 0, last_stored_turn_ = -1e9; int since_lock_ = 0;   // frames since the lock: the first ones have no velocity yet, their matches are less reliable
};
}  // namespace scanner
