#pragma once
#include <deque>
#include <filesystem>
#include <optional>
#include <nlohmann/json.hpp>
#include <vector>
#include "turntable/tracker.hpp"
namespace scanner {
// The pose of a disc that stands still, from the frames of the tracker: waits until the disc has stopped moving, then
// takes the median of the last `frames` poses. Rotation and shift are used as the tracker gives them (all six values).
struct PoseMeasureParams {
  int frames = 30;          // poses in the window
  double still_deg = 0.1;   // still: the first and the second half of the window agree within this turn ...
  double still_mm = 0.2;    // ... and this shift
};
struct PoseMeasurement {
  bool ok = false;          // window full and still
  Rigid pose;               // rig <- turntable (median of the window)
  AxisPose axis;            // the same against the calibrated axis
  int frames = 0;           // poses in the window
  double drift_deg = 0, drift_mm = 0;     // first half against second half of the window
  double spread_deg = 0, spread_mm = 0;   // rms distance of a single frame from the median
  double rms_px = 0;        // mean dot error of the frames
  int dots[2] = {0, 0};     // mean dots used, per camera
};
// Median of poses: translation per component, rotation as the median rotation vector about the first pose.
Rigid median_pose(const std::vector<Rigid>& poses);
// The measurement as JSON (what `scanner pose --out` writes and `scanner scan --pose` reads) and back: only the rig <- turntable pose is needed.
nlohmann::json pose_to_json(const PoseMeasurement& m);
std::optional<Rigid> pose_from_json(const nlohmann::json& j);   // nullopt if it has no usable pose (not ok, or malformed)
std::optional<Rigid> read_pose_file(const std::filesystem::path& f);
// How far the disc moved between two poses: the total rotation in degrees and the shift of the turntable origin in mm.
struct PoseMove { double deg = 0, mm = 0; };
PoseMove pose_move(const Rigid& from, const Rigid& to);
class PoseCollector {
public:
  PoseCollector(const PoseMeasureParams& p, const Rigid& axis_from_rig) : p_(p), axis_from_rig_(axis_from_rig) {}
  // A pose that is not valid (lock lost) starts the window over; a fresh search (acquired) is skipped: it fits with wider gates and is less exact.
  void add(const PoseEstimate& e);
  PoseMeasurement state() const;   // of the window as it is now
  int size() const { return int(win_.size()); }
  void reset() { win_.clear(); }
private:
  PoseMeasureParams p_;
  Rigid axis_from_rig_;
  std::deque<PoseEstimate> win_;
};
}  // namespace scanner
