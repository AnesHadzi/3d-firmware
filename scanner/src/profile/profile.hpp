#pragma once
#include <array>
#include <optional>
#include <vector>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "geometry/ply.hpp"
#include "laser/peaks.hpp"
namespace scanner {
struct ProfileStats {
  std::array<int, 6> reasons_cam0{}, reasons_cam1{};   // count per Reason
  int two_cam = 0, one_cam0 = 0, one_cam1 = 0, rejected_plane = 0, unmatched = 0;
  int unmatched_none = 0, unmatched_multi = 0;   // epipolar: no cam1 peak near the line / several segments
  int stray = 0;   // points dropped by drop_stray
  int off_sheet = 0;   // pairs dropped because they are off the swept laser's sheet (LaserSheet)
  int trimmed = 0;   // points dropped by trim_line_ends
  double plane_drift_mm = 0;   // mean signed distance of two-camera points to the plane; 0 if none or no plane
  double gap_mean_mm = 0;      // mean midpoint gap of two-camera points; 0 if none
  // Distance of every triangulated pair (accepted or not) from the laser plane, per camera, split by how steeply that
  // camera's ray meets the plane (sin of the angle: below 0.15, 0.15-0.25, 0.25-0.35, above). Bins of 0.025 mm, bin 20 is
  // 0 +- 0.0125 mm, the first and last bins also hold everything beyond. Tells noise (a narrow hill) from wrong pairs (a flat tail).
  static constexpr int kDistBins = 41, kAngleBins = 4;
  std::array<std::array<int, kDistBins>, kAngleBins> dist_cam0{}, dist_cam1{};
};
struct ProfileResult { std::vector<ProfilePoint> points; ProfileStats stats; };
// Spec 5.8. With a plane: partner search by plane prediction, one-camera points via ray∩plane (weight /1.96).
// Without a plane: epipolar partner search, two-camera points only.
// Weight of a two-camera point = 1 / max(0.5*(fwhm0+fwhm1), 1)^2; one-camera = 1 / max(fwhm,1)^2 / 1.96.
ProfileResult build_profile(const StereoModel& m, const std::optional<Plane>& plane,
                            const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg);
// Drops the points of one laser line that have fewer than `neighbors` others within radius_mm (0 = off): floating
// points, mostly at edges. Returns how many were dropped.
int drop_stray(std::vector<ProfilePoint>& line, double radius_mm, int neighbors);
// Drops the `trim` points at each end of every piece of one laser line (0 = off): where the line falls off an edge its
// stripe lands half on the object, half behind it, and the point is off the surface. A piece ends where image rows are
// missing or the next point is further than jump_mm. Returns how many were dropped.
int trim_line_ends(std::vector<ProfilePoint>& line, LineAxis axis, int trim, double jump_mm);
// Writes <dir>/stepKKK.ply and <dir>/stepKKK.json (stats; finite numbers only).
void write_profile(const std::filesystem::path& dir, int step, const ProfileResult& r, double elapsed_ms);
// Only the stats file (a scan writes the points itself while it runs).
void write_profile_stats(const std::filesystem::path& file, int step, size_t points, const ProfileStats& s, double elapsed_ms);
// Adds b's counts to a; drift and gap are means over two-camera points, so they are weighted by two_cam.
void merge_stats(ProfileStats& a, const ProfileStats& b);
}
