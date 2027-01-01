#pragma once
#include <array>
#include <vector>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/ply.hpp"
#include "laser/peaks.hpp"
namespace scanner {
struct ProfileStats {
  std::array<int, 6> reasons_cam0{}, reasons_cam1{};   // count per Reason
  int two_cam = 0;     // points: a peak of each camera whose rays meet
  int wide_gap = 0;    // pairs dropped because their rays pass further apart than max_gap_mm
  int unmatched = 0;   // camera 0 peaks without a partner
  int unmatched_none = 0, unmatched_multi = 0;   // ... because camera 1 has no peak near the epipolar line / has several line pieces there
  int stray = 0;   // points dropped by drop_stray
  int off_sheet = 0;   // pairs dropped because they are off the swept laser's sheet (LaserSheet)
  int trimmed = 0;   // points dropped by trim_line_ends
  double gap_mean_mm = 0;      // mean midpoint gap of two-camera points; 0 if none
};
struct ProfileResult { std::vector<ProfilePoint> points; ProfileStats stats; };
// The 3D points (rig frame) of one picture pair from its laser peaks. Partners are found by the epipolar geometry alone:
// the laser moves, so it says nothing about where a point is. Weight of a point = 1 / max(mean fwhm, 1)^2, less for doubtful and dim peaks.
ProfileResult build_profile(const StereoModel& m, const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg);
// Drops the points of one laser line that have fewer than `neighbors` others within radius_mm (0 = off): floating
// points, mostly at edges. Returns how many were dropped.
int drop_stray(std::vector<ProfilePoint>& line, double radius_mm, int neighbors);
// Drops the `trim` points at each end of every piece of one laser line (0 = off): where the line falls off an edge its
// stripe lands half on the object, half behind it, and the point is off the surface. A piece ends where image rows are
// missing or the next point is further than jump_mm. Returns how many were dropped.
int trim_line_ends(std::vector<ProfilePoint>& line, LineAxis axis, int trim, double jump_mm);
// The stats of a scan as JSON (a number that is not finite is null); points: how many the scan has.
void write_profile_stats(const std::filesystem::path& file, size_t points, const ProfileStats& s, double elapsed_ms, double exposure_us = 0, double gain = 0);   // exposure and gain of the laser pictures, 0: left out
// Adds b's counts to a; the gap is a mean over the points, so it is weighted by two_cam.
void merge_stats(ProfileStats& a, const ProfileStats& b);
}
