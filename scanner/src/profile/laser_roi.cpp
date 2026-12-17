#include "profile/laser_roi.hpp"
#include <algorithm>
#include "geometry/rays.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
LaserRoi make_laser_roi(const StereoModel& m, const Plane& plane, int cam, LineAxis axis, double z_min_mm, double z_max_mm,
                        double margin_px) {
  return make_laser_roi(m, plane, cam, axis, [&](const cv::Vec3d& X) { return X[2] >= z_min_mm && X[2] <= z_max_mm; }, margin_px);
}

double roi_area_share(const LaserRoi& roi, int line_length) {
  if (roi.lo.empty() || line_length <= 0) return 0;
  double sum = 0;
  for (size_t i = 0; i < roi.lo.size(); ++i) sum += std::max(0, roi.hi[i] - roi.lo[i]);
  return sum / (double(roi.lo.size()) * line_length);
}

LaserRoi make_laser_roi(const StereoModel& m, const Plane& plane, int cam, LineAxis axis,
                        const std::function<bool(const cv::Vec3d&)>& inside, double margin_px) {
  const CameraModel& cm = cam == 0 ? m.cam0 : m.cam1;
  const bool rows = axis == LineAxis::Rows;
  const int nlines = rows ? cm.size.height : cm.size.width, len = rows ? cm.size.width : cm.size.height;
  constexpr int kStep = 16;   // samples along a line; the range is widened by one step
  std::vector<cv::Point2d> px;
  std::vector<int> ks;
  for (int k = 0; k < len + kStep; k += kStep) ks.push_back(std::min(k, len - 1));
  ks.erase(std::unique(ks.begin(), ks.end()), ks.end());
  px.reserve(size_t(nlines) * ks.size());
  for (int i = 0; i < nlines; ++i)
    for (int k : ks) px.emplace_back(rows ? k : i, rows ? i : k);
  const std::vector<cv::Vec3d> dirs = pixel_dirs(cm, px);
  LaserRoi roi;
  roi.lo.assign(size_t(nlines), 0);
  roi.hi.assign(size_t(nlines), 0);
  for (int i = 0; i < nlines; ++i) {
    int kmin = len, kmax = -1;
    for (size_t s = 0; s < ks.size(); ++s) {
      const cv::Vec3d& d = dirs[size_t(i) * ks.size() + s];
      const Ray r = cam == 0 ? cam0_ray(d) : cam1_ray(m, d);
      const auto hit = intersect(r, plane);
      if (!hit || !inside(*hit)) continue;
      kmin = std::min(kmin, ks[s]); kmax = std::max(kmax, ks[s]);
    }
    if (kmax < 0) continue;   // the plane does not cross this line inside the working volume
    roi.lo[size_t(i)] = std::max(0, int(kmin - kStep - margin_px));
    roi.hi[size_t(i)] = std::min(len, int(kmax + kStep + margin_px) + 1);
  }
  return roi;
}

LaserRoi make_volume_roi(const StereoModel& m, int cam, LineAxis axis, const std::vector<cv::Vec3d>& outline, double margin_px) {
  const CameraModel& cm = cam == 0 ? m.cam0 : m.cam1;
  const bool rows = axis == LineAxis::Rows;
  const int nlines = rows ? cm.size.height : cm.size.width, len = rows ? cm.size.width : cm.size.height;
  const Rigid c = cam_from_rig(m, cam);
  std::vector<cv::Point2d> pts;   // (position along the line, line)
  for (const auto& X : outline) {
    cv::Vec2d px;
    if (!project_pixel(cm, c * X, px)) continue;
    pts.emplace_back(rows ? px[0] : px[1], rows ? px[1] : px[0]);
  }
  LaserRoi roi;
  roi.lo.assign(size_t(nlines), 0);
  roi.hi.assign(size_t(nlines), 0);
  if (pts.size() < 3) return roi;
  std::sort(pts.begin(), pts.end(), [](const cv::Point2d& a, const cv::Point2d& b) { return a.x < b.x || (a.x == b.x && a.y < b.y); });
  auto cross = [](const cv::Point2d& o, const cv::Point2d& a, const cv::Point2d& b) { return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x); };
  std::vector<cv::Point2d> hull(2 * pts.size());   // Andrew's monotone chain
  size_t k = 0;
  for (size_t i = 0; i < pts.size(); ++i) { while (k >= 2 && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0) --k; hull[k++] = pts[i]; }
  for (size_t i = pts.size() - 1, t = k + 1; i-- > 0;) { while (k >= t && cross(hull[k - 2], hull[k - 1], pts[i]) <= 0) --k; hull[k++] = pts[i]; }
  hull.resize(k - 1);
  for (int i = 0; i < nlines; ++i) {
    double lo = 1e30, hi = -1e30;
    for (size_t e = 0; e < hull.size(); ++e) {
      const cv::Point2d& a = hull[e]; const cv::Point2d& b = hull[(e + 1) % hull.size()];
      if ((a.y - i) * (b.y - i) > 0) continue;   // the edge does not reach this line
      if (a.y == b.y) { lo = std::min({lo, a.x, b.x}); hi = std::max({hi, a.x, b.x}); continue; }
      const double x = a.x + (b.x - a.x) * (i - a.y) / (b.y - a.y);
      lo = std::min(lo, x); hi = std::max(hi, x);
    }
    if (hi < lo) continue;
    roi.lo[size_t(i)] = std::max(0, int(lo - margin_px));
    roi.hi[size_t(i)] = std::min(len, int(hi + margin_px) + 1);
  }
  return roi;
}
}  // namespace scanner
