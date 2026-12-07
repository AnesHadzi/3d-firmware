#include "calib/plane_fit.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>
#include "common/errors.hpp"
#include "profile/profile.hpp"
namespace scanner {
namespace {
constexpr int kMinPoints = 100;
constexpr int kBins = 10;
constexpr double kSmileFloorMm = 1e-3;   // below this the bin span is numerical noise, never a smile
}  // namespace

PlaneFitReport fit_laser_plane(const StereoModel& m, const std::vector<std::pair<Peaks, Peaks>>& stops,
                               const ProfileConfig& cfg) {
  std::vector<cv::Vec3d> pts;
  for (const auto& [p0, p1] : stops) {
    const ProfileResult pr = build_profile(m, std::nullopt, p0, p1, cfg);
    for (const auto& p : pr.points)
      if (p.source == 2) pts.emplace_back(p.X[0], p.X[1], p.X[2]);
  }
  PlaneFitReport rep;
  rep.n_points = int(pts.size());
  if (rep.n_points < kMinPoints)
    throw CalibError("laser plane fit: only " + std::to_string(rep.n_points) + " two-camera points from " +
                     std::to_string(stops.size()) + " stops (need " + std::to_string(kMinPoints) + ")");
  const auto fit = fit_plane_ransac(pts, cfg.ransac_inlier_mm, cfg.ransac_iters, 1);
  if (!fit) throw CalibError("laser plane fit: RANSAC found no plane in " + std::to_string(rep.n_points) + " points");
  rep.plane = fit->plane;
  rep.plane.n_points = int(fit->inliers.size());
  rep.inlier_share = double(fit->inliers.size()) / double(pts.size());

  // Residual against the position along the laser line: the image line axis of cam0 projected into the plane.
  const cv::Vec3d axis = cfg.line_axis == LineAxis::Cols ? cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0);
  cv::Vec3d u = axis - rep.plane.n * axis.dot(rep.plane.n);
  if (cv::norm(u) < 1e-9) u = cv::Vec3d(0, 0, 1) - rep.plane.n * rep.plane.n[2];
  u *= 1.0 / cv::norm(u);
  double lo = std::numeric_limits<double>::max(), hi = std::numeric_limits<double>::lowest();
  for (int i : fit->inliers) { const double s = pts[size_t(i)].dot(u); lo = std::min(lo, s); hi = std::max(hi, s); }
  std::vector<double> sum(kBins, 0.0);
  std::vector<int> cnt(kBins, 0);
  const double width = std::max(hi - lo, 1e-9);
  for (int i : fit->inliers) {
    const cv::Vec3d& X = pts[size_t(i)];
    const int b = std::clamp(int((X.dot(u) - lo) / width * kBins), 0, kBins - 1);
    sum[size_t(b)] += X.dot(rep.plane.n) - rep.plane.d;
    ++cnt[size_t(b)];
  }
  rep.bin_mean_mm.assign(kBins, 0.0);   // empty bins stay 0 and are left out of the span
  double bmin = std::numeric_limits<double>::max(), bmax = std::numeric_limits<double>::lowest();
  for (int b = 0; b < kBins; ++b) {
    if (!cnt[size_t(b)]) continue;
    rep.bin_mean_mm[size_t(b)] = sum[size_t(b)] / cnt[size_t(b)];
    bmin = std::min(bmin, rep.bin_mean_mm[size_t(b)]);
    bmax = std::max(bmax, rep.bin_mean_mm[size_t(b)]);
  }
  const double span = bmax >= bmin ? bmax - bmin : 0.0;
  rep.smile_warning = span > std::max(2.0 * rep.plane.rms_mm, kSmileFloorMm);

  std::ostringstream o;
  char b[200];
  std::snprintf(b, sizeof b, "laser plane: n = (%.6f, %.6f, %.6f), d = %.4f mm\n", rep.plane.n[0], rep.plane.n[1],
                rep.plane.n[2], rep.plane.d);
  o << b;
  std::snprintf(b, sizeof b, "RMS %.4f mm, inliers %d of %d (%.1f%%), stops %zu\n", rep.plane.rms_mm,
                rep.plane.n_points, rep.n_points, 100.0 * rep.inlier_share, stops.size());
  o << b << "residual by position along the line (" << kBins << " bins, mm):";
  for (int k = 0; k < kBins; ++k) {
    std::snprintf(b, sizeof b, " %s", cnt[size_t(k)] ? std::to_string(rep.bin_mean_mm[size_t(k)]).c_str() : "-");
    o << b;
  }
  std::snprintf(b, sizeof b, "\nbin span %.4f mm\n", span);
  o << b;
  if (rep.smile_warning) {
    std::snprintf(b, sizeof b, "WARNING: smile: bin means span %.4f mm > 2 x RMS (%.4f mm); laser sheet is not flat\n",
                  span, 2.0 * rep.plane.rms_mm);
    o << b;
  }
  rep.text = o.str();
  return rep;
}
}  // namespace scanner
