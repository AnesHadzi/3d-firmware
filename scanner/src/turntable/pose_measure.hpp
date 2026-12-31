#pragma once
#include <deque>
#include <filesystem>
#include <optional>
#include <nlohmann/json.hpp>
#include <vector>
#include "turntable/dot_log.hpp"
#include "turntable/tracker.hpp"
namespace scanner {
// The pose of a disc that stands still, from the frames of the tracker: waits until the disc has stopped moving, then
// takes the median of the last `frames` poses. Rotation and shift are used as the tracker gives them (all six values).
struct PoseMeasureParams {
  int frames = 30;          // poses in the window
  double still_deg = 0.1;   // still: the first and the second half of the window agree within this turn ...
  double still_mm = 0.2;    // ... and this shift
  double min_arc_deg = 90;  // the dots must cover at least this much of the ring (dot_coverage), or there is no pose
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
  int dot_count = 0;        // median number of different dots
  double arc_deg = 0;       // median arc of the ring they cover
  cv::Vec3d cam1_turn{0, 0, 0};   // how camera 1 stood against its calibration (rad, camera_drift.hpp): the pose and the laser points need it
};
// Median of poses: translation per component, rotation as the median rotation vector about the first pose.
Rigid median_pose(const std::vector<Rigid>& poses);
// The measurement as JSON (what `scanner pose --out` writes and `scanner scan --pose` reads) and back: only the rig <- turntable pose is needed.
nlohmann::json pose_to_json(const PoseMeasurement& m);
std::optional<Rigid> pose_from_json(const nlohmann::json& j);   // nullopt if it has no usable pose (not ok, or malformed)
std::optional<Rigid> read_pose_file(const std::filesystem::path& f);
cv::Vec3d cam1_turn_from_json(const nlohmann::json& j);   // rad; 0 if the pose has none
cv::Vec3d read_cam1_turn(const std::filesystem::path& f);
// How far the disc moved between two poses: the total rotation in degrees and the shift of the turntable origin in mm.
struct PoseMove { double deg = 0, mm = 0; };
PoseMove pose_move(const Rigid& from, const Rigid& to);
// How much repeated measurements of one unmoved pose differ: standard deviations.
struct PoseNoise { int n = 0; double turn_deg = 0, tilt_deg = 0, shift_mm = 0; };
PoseNoise pose_noise(const Rigid& axis_from_rig, const std::vector<Rigid>& poses);
class PoseCollector {
public:
  PoseCollector(const PoseMeasureParams& p, const Rigid& axis_from_rig) : p_(p), axis_from_rig_(axis_from_rig) {}
  // A pose that is not valid (lock lost) starts the window over; a fresh search (acquired) is skipped: it fits with wider gates and is less exact.
  void add(const PoseEstimate& e);
  PoseMeasurement state() const;   // of the window as it is now
  int size() const { return int(win_.size()); }
  std::vector<DotFrame> sightings() const {   // the dots of the frames in the window (for the dot record)
    std::vector<DotFrame> f;
    for (const PoseEstimate& e : win_) f.push_back({e.found, e.kept});
    return f;
  }
  std::vector<DotMeas> measurements() const {   // the kept dots of every frame in the window
    std::vector<DotMeas> out;
    for (const PoseEstimate& e : win_) out.insert(out.end(), e.kept.begin(), e.kept.end());
    return out;
  }
  void reset() { win_.clear(); }
private:
  PoseMeasureParams p_;
  Rigid axis_from_rig_;
  std::deque<PoseEstimate> win_;
};
// Can a search for the dots be believed? One picture in a hundred gets them numbered some dots (5 deg each) wrong, and nothing in the
// picture shows it. So a search counts at once only where the motor should have put the disc; anywhere else (a gear that slipped, or
// nothing known yet) only when kSame searches in a row say the same.
class SearchCheck {
public:
  static constexpr double kNearDeg = 2.5;   // half the way to the next dot
  static constexpr int kSame = 5;
  explicit SearchCheck(std::optional<double> expect_deg) : expect_(expect_deg) {}
  bool believe(double theta_deg);
private:
  std::optional<double> expect_;
  double last_ = 0;
  int same_ = 0;
};
}  // namespace scanner
