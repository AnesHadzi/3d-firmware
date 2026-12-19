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

LaserRoi make_disc_roi(const StereoModel& m, int cam, LineAxis axis, const std::vector<cv::Vec3d>& rim, double margin_px) {
  const CameraModel& cm = cam == 0 ? m.cam0 : m.cam1;
  const bool rows = axis == LineAxis::Rows;
  const int nlines = rows ? cm.size.height : cm.size.width, len = rows ? cm.size.width : cm.size.height;
  const Rigid c = cam_from_rig(m, cam);
  // Pixel box of the disc edge: left, right and the lowest row. Above it nothing is cut: a part stands on the disc and
  // reaches up in the picture.
  double x0 = 1e30, x1 = -1e30, y1 = -1e30;
  for (const auto& X : rim) {
    cv::Vec2d px;
    if (!project_pixel(cm, c * X, px)) continue;
    x0 = std::min(x0, px[0]); x1 = std::max(x1, px[0]); y1 = std::max(y1, px[1]);
  }
  LaserRoi roi;
  roi.lo.assign(size_t(nlines), 0);
  roi.hi.assign(size_t(nlines), 0);
  if (x1 < x0) return roi;
  const int xl = std::max(0, int(x0 - margin_px)), xr = std::min(cm.size.width, int(x1 + margin_px) + 1);
  const int yb = std::min(cm.size.height, int(y1 + margin_px) + 1);   // rows 0 .. yb-1 are kept
  for (int i = 0; i < nlines; ++i) {
    if (rows) {   // a line is a row: kept down to the disc's lowest row, between its left and right edge
      if (i < yb) { roi.lo[size_t(i)] = xl; roi.hi[size_t(i)] = xr; }
    } else if (i >= xl && i < xr) {   // a line is a column: kept between the edges, from the top down to the lowest row
      roi.lo[size_t(i)] = 0; roi.hi[size_t(i)] = std::min(len, yb);
    }
  }
  return roi;
}
}  // namespace scanner
