#include "geometry/rays.hpp"
#include <cmath>
#include <opencv2/calib3d.hpp>
namespace scanner {
namespace {
cv::Mat dist_mat(const CameraModel& cam) { return cv::Mat(cam.dist, true).reshape(1, 1); }

cv::Point2d project(const CameraModel& cam, const cv::Matx33d& R, const cv::Vec3d& T, const cv::Vec3d& X) {
  cv::Vec3d rvec;
  cv::Rodrigues(R, rvec);
  std::vector<cv::Point3d> obj{cv::Point3d(X[0], X[1], X[2])};
  std::vector<cv::Point2d> img;
  cv::projectPoints(obj, rvec, T, cv::Mat(cam.K), dist_mat(cam), img);
  return img[0];
}
}  // namespace

std::vector<cv::Vec3d> pixel_dirs(const CameraModel& cam, const std::vector<cv::Point2d>& px) {
  std::vector<cv::Vec3d> out;
  if (px.empty()) return out;
  std::vector<cv::Point2d> norm;
  // Default undistortPoints stops after 5 iterations; ask for full convergence (sub-1e-9 rad accuracy).
  cv::undistortPoints(px, norm, cv::Mat(cam.K), dist_mat(cam), cv::noArray(), cv::noArray(),
                      cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-14));
  out.reserve(norm.size());
  for (const auto& n : norm) out.push_back(cv::normalize(cv::Vec3d(n.x, n.y, 1.0)));
  return out;
}

Ray cam0_ray(const cv::Vec3d& dir_cam0) { return Ray{cv::Vec3d(0, 0, 0), cv::normalize(dir_cam0)}; }

Ray cam1_ray(const StereoModel& m, const cv::Vec3d& dir_cam1) {
  const cv::Matx33d Rt = m.R.t();
  return Ray{-(Rt * m.T), cv::normalize(Rt * dir_cam1)};
}

cv::Point2d project_cam0(const StereoModel& m, const cv::Vec3d& X) {
  return project(m.cam0, cv::Matx33d::eye(), cv::Vec3d(0, 0, 0), X);
}

cv::Point2d project_cam1(const StereoModel& m, const cv::Vec3d& X) { return project(m.cam1, m.R, m.T, X); }

std::optional<Triangulated> triangulate_midpoint(const Ray& a, const Ray& b) {
  const cv::Vec3d w = a.o - b.o;
  const double bb = a.d.dot(b.d), d = a.d.dot(w), e = b.d.dot(w), den = 1.0 - bb * bb;
  if (den < 1e-12) return std::nullopt;
  const double s = (bb * e - d) / den, t = (e - bb * d) / den;
  if (s <= 0 || t <= 0) return std::nullopt;
  const cv::Vec3d pa = a.o + s * a.d, pb = b.o + t * b.d;
  return Triangulated{0.5 * (pa + pb), cv::norm(pa - pb)};
}
}  // namespace scanner
