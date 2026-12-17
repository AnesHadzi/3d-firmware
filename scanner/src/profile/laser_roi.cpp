#include "profile/laser_roi.hpp"
#include <algorithm>
#include "geometry/rays.hpp"
namespace scanner {
LaserRoi make_laser_roi(const StereoModel& m, const Plane& plane, int cam, LineAxis axis, double z_min_mm, double z_max_mm,
                        double margin_px) {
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
      if (!hit || (*hit)[2] < z_min_mm || (*hit)[2] > z_max_mm) continue;
      kmin = std::min(kmin, ks[s]); kmax = std::max(kmax, ks[s]);
    }
    if (kmax < 0) continue;   // the plane does not cross this line in the working depth
    roi.lo[size_t(i)] = std::max(0, int(kmin - kStep - margin_px));
    roi.hi[size_t(i)] = std::min(len, int(kmax + kStep + margin_px) + 1);
  }
  return roi;
}
}  // namespace scanner
