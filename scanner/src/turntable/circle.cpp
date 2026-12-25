#include "turntable/circle.hpp"
#include <algorithm>
#include <cmath>
namespace scanner {
bool fit_circle(const std::vector<cv::Vec3d>& P, Circle3& out) {
  const int n = int(P.size());
  if (n < 4) return false;
  cv::Vec3d mean(0, 0, 0);
  for (const auto& p : P) mean += p;
  mean *= 1.0 / n;
  cv::Mat A(n, 3, CV_64F);
  for (int i = 0; i < n; ++i) for (int k = 0; k < 3; ++k) A.at<double>(i, k) = P[size_t(i)][k] - mean[k];
  cv::SVD svd(A, cv::SVD::FULL_UV);
  const cv::Vec3d e1(svd.vt.at<double>(0, 0), svd.vt.at<double>(0, 1), svd.vt.at<double>(0, 2)),
                  e2(svd.vt.at<double>(1, 0), svd.vt.at<double>(1, 1), svd.vt.at<double>(1, 2)),
                  nrm(svd.vt.at<double>(2, 0), svd.vt.at<double>(2, 1), svd.vt.at<double>(2, 2));
  cv::Mat M(n, 3, CV_64F), b(n, 1, CV_64F);
  for (int i = 0; i < n; ++i) {
    const cv::Vec3d d = P[size_t(i)] - mean;
    const double x = d.dot(e1), y = d.dot(e2);
    M.at<double>(i, 0) = 2 * x; M.at<double>(i, 1) = 2 * y; M.at<double>(i, 2) = 1; b.at<double>(i) = x * x + y * y;
  }
  cv::Mat sol;
  if (!cv::solve(M, b, sol, cv::DECOMP_SVD)) return false;
  const double cx = sol.at<double>(0), cy = sol.at<double>(1);
  out.c = mean + cx * e1 + cy * e2;
  out.r = std::sqrt(std::max(0.0, sol.at<double>(2) + cx * cx + cy * cy));
  out.n = nrm;
  return true;
}
}  // namespace scanner
