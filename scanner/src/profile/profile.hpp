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
  double plane_drift_mm = 0;   // mean signed distance of two-camera points to the plane; 0 if none or no plane
  double gap_mean_mm = 0;      // mean midpoint gap of two-camera points; 0 if none
};
struct ProfileResult { std::vector<ProfilePoint> points; ProfileStats stats; };
// Spec 5.8. With a plane: partner search by plane prediction, one-camera points via ray∩plane (weight /1.96).
// Without a plane: epipolar partner search, two-camera points only.
// Weight of a two-camera point = 1 / max(0.5*(fwhm0+fwhm1), 1)^2; one-camera = 1 / max(fwhm,1)^2 / 1.96.
ProfileResult build_profile(const StereoModel& m, const std::optional<Plane>& plane,
                            const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg);
// Writes <dir>/stepKKK.ply and <dir>/stepKKK.json (stats; finite numbers only).
void write_profile(const std::filesystem::path& dir, int step, const ProfileResult& r, double elapsed_ms);
// Only the stats file (a scan writes the points itself while it runs).
void write_profile_stats(const std::filesystem::path& file, int step, size_t points, const ProfileStats& s, double elapsed_ms);
// Adds b's counts to a; drift and gap are means over two-camera points, so they are weighted by two_cam.
void merge_stats(ProfileStats& a, const ProfileStats& b);
}
