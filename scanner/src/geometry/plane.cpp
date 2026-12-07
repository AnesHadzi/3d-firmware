#include "geometry/plane.hpp"
#include <cmath>
#include <random>
#include <stdexcept>
namespace scanner {
double signed_distance(const Plane& p, const cv::Vec3d& X) { return p.n.dot(X) - p.d; }

std::optional<cv::Vec3d> intersect(const Ray& r, const Plane& p) {
  const double nd = p.n.dot(r.d);
  if (std::abs(nd) < 1e-9) return std::nullopt;
  const double t = (p.d - p.n.dot(r.o)) / nd;
  if (t < 0) return std::nullopt;
  return r.o + t * r.d;
}

Plane fit_plane_lsq(const std::vector<cv::Vec3d>& pts) {
  if (pts.size() < 3) throw std::invalid_argument("fit_plane_lsq: need >= 3 points");
  cv::Vec3d c(0, 0, 0);
  for (const auto& p : pts) c += p;
  c *= 1.0 / double(pts.size());
  cv::Matx33d S = cv::Matx33d::zeros();
  for (const auto& p : pts) {
    const cv::Vec3d q = p - c;
    S += q * q.t();
  }
  cv::Mat w, u, vt;
  cv::SVD::compute(cv::Mat(S), w, u, vt);
  Plane pl;
  pl.n = cv::normalize(cv::Vec3d(vt.at<double>(2, 0), vt.at<double>(2, 1), vt.at<double>(2, 2)));
  pl.d = pl.n.dot(c);
  if (pl.d < 0) { pl.n = -pl.n; pl.d = -pl.d; }
  double ss = 0;
  for (const auto& p : pts) { const double e = signed_distance(pl, p); ss += e * e; }
  pl.rms_mm = std::sqrt(ss / double(pts.size()));
  pl.n_points = int(pts.size());
  return pl;
}

namespace {
std::vector<int> inliers_of(const Plane& pl, const std::vector<cv::Vec3d>& pts, double tol) {
  std::vector<int> in;
  for (size_t i = 0; i < pts.size(); ++i)
    if (std::abs(signed_distance(pl, pts[i])) <= tol) in.push_back(int(i));
  return in;
}
std::vector<cv::Vec3d> subset(const std::vector<cv::Vec3d>& pts, const std::vector<int>& idx) {
  std::vector<cv::Vec3d> out;
  out.reserve(idx.size());
  for (int i : idx) out.push_back(pts[size_t(i)]);
  return out;
}
}  // namespace

std::optional<PlaneFit> fit_plane_ransac(const std::vector<cv::Vec3d>& pts, double inlier_mm, int iters, uint64_t seed) {
  const size_t n = pts.size();
  if (n < 3) return std::nullopt;
  std::mt19937_64 rng(seed);
  std::uniform_int_distribution<size_t> pick(0, n - 1);
  size_t best_count = 0;
  Plane best;
  for (int it = 0; it < iters; ++it) {
    const size_t i = pick(rng);
    size_t j = pick(rng), k = pick(rng);
    if (i == j || i == k || j == k) continue;
    const cv::Vec3d cr = (pts[j] - pts[i]).cross(pts[k] - pts[i]);
    const double len = cv::norm(cr);
    if (len < 1e-9) continue;
    Plane cand;
    cand.n = cr * (1.0 / len);
    cand.d = cand.n.dot(pts[i]);
    size_t count = 0;
    for (const auto& p : pts)
      if (std::abs(signed_distance(cand, p)) <= inlier_mm) ++count;
    if (count > best_count) { best_count = count; best = cand; }
  }
  if (best_count < 3) return std::nullopt;
  std::vector<int> in = inliers_of(best, pts, inlier_mm);
  Plane refit = fit_plane_lsq(subset(pts, in));
  std::vector<int> in2 = inliers_of(refit, pts, inlier_mm);
  if (in2.size() >= 3) {
    in = std::move(in2);
    refit = fit_plane_lsq(subset(pts, in));   // rms_mm / n_points describe the final inlier set
  }
  return PlaneFit{refit, in};
}
}  // namespace scanner
