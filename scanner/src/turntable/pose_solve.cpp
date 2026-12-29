#include "turntable/pose_solve.hpp"
#include <algorithm>
#include <array>
#include <cmath>
namespace scanner {
namespace {
using Vec6 = std::array<double, 6>;
using Mat6 = std::array<std::array<double, 6>, 6>;

bool solve6(Mat6 A, Vec6 b, Vec6& x) {   // Cholesky; false if not positive definite
  Mat6 L{};
  for (int i = 0; i < 6; ++i)
    for (int j = 0; j <= i; ++j) {
      double s = A[i][j];
      for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
      if (i == j) { if (s <= 1e-18) return false; L[i][i] = std::sqrt(s); }
      else L[i][j] = s / L[j][j];
    }
  Vec6 y{};
  for (int i = 0; i < 6; ++i) { double s = b[i]; for (int k = 0; k < i; ++k) s -= L[i][k] * y[k]; y[i] = s / L[i][i]; }
  for (int i = 5; i >= 0; --i) { double s = y[i]; for (int k = i + 1; k < 6; ++k) s -= L[k][i] * x[k]; x[i] = s / L[i][i]; }
  return true;
}
bool invert6(const Mat6& A, Mat6& inv) {
  for (int c = 0; c < 6; ++c) {
    Vec6 e{}, x{};
    e[c] = 1;
    if (!solve6(A, e, x)) return false;
    for (int r = 0; r < 6; ++r) inv[r][c] = x[r];
  }
  return true;
}
Rigid apply_delta(const Rigid& T, const Vec6& d) {
  return Rigid{rot_exp({d[0], d[1], d[2]}) * T.R, T.t + cv::Vec3d(d[3], d[4], d[5])};
}
// Residual (u, v observed - predicted) of every kept measurement; false entries are skipped by the caller.
struct Evaluator {
  const StereoModel& m; const DotTable& table; const std::vector<DotMeas>& meas; int rim;
  Rigid cam[2];
  Evaluator(const StereoModel& mm, const DotTable& t, const std::vector<DotMeas>& ms, int r) : m(mm), table(t), meas(ms), rim(r) {
    cam[0] = cam_from_rig(m, 0); cam[1] = cam_from_rig(m, 1);
  }
  bool pred(size_t i, const Rigid& T, cv::Vec2d& px) const {
    return predict_dot_pixel(m, meas[i].cam, table.dots[size_t(meas[i].idx)], T, rim, px);
  }
};
}  // namespace

bool predict_dot_pixel(const StereoModel& m, int cam, const TableDot& d, const Rigid& T, int rim_samples, cv::Vec2d& px) {
  const CameraModel& cm = cam == 0 ? m.cam0 : m.cam1;
  const Rigid C = cam == 0 ? Rigid{} : Rigid{m.R, m.T};
  const Rigid TC = C * T;   // camera <- turntable
  if (rim_samples < 3) return project_pixel(cm, TC * d.X, px);
  thread_local std::vector<cv::Vec3d> rim;
  dot_rim(d, rim_samples, rim);
  // The area center of the dot's outline, which is what the detector measures. Neither the picture of the dot's center nor
  // the mean of the rim is there when the dot is slanted or the lens bends it (0.07 and 0.03 px off on the scanner).
  cv::Vec2d first, before, sum(0, 0);
  double area = 0;
  for (size_t k = 0; k < rim.size(); ++k) {
    cv::Vec2d q;
    if (!project_pixel(cm, TC * rim[k], q)) return false;
    if (k == 0) { first = q; continue; }
    q -= first;
    if (k > 1) {
      const double x = before[0] * q[1] - q[0] * before[1];
      area += x;
      sum += x * (before + q);
    }
    before = q;
  }
  if (std::abs(area) < 1e-9) return project_pixel(cm, TC * d.X, px);   // seen edge-on
  px = first + sum * (1 / (3 * area));
  return true;
}

double dot_view_cos(const StereoModel& m, int cam, const TableDot& d, const Rigid& T) {
  const Rigid C = cam == 0 ? Rigid{} : Rigid{m.R, m.T};
  const Rigid TC = C * T;
  const cv::Vec3d Xc = TC * d.X, nc = TC.R * d.n;
  const double dist = cv::norm(Xc);
  return dist > 1e-6 ? -nc.dot(Xc) / dist : -1;
}
bool dot_faces_camera(const StereoModel& m, int cam, const TableDot& d, const Rigid& T, double cos_min) {
  return dot_view_cos(m, cam, d, T) > cos_min;
}

PoseSolution solve_pose(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, const Rigid& init,
                        const SolveParams& p) {
  PoseSolution sol;
  sol.pose = init;
  sol.resid.assign(meas.size(), -1);
  sol.kept.assign(meas.size(), 0);
  if (meas.size() < 4) return sol;
  Evaluator ev(m, table, meas, p.rim_samples);
  std::vector<char> use(meas.size(), 1);
  const double steps[6] = {1e-5, 1e-5, 1e-5, 1e-3, 1e-3, 1e-3};

  Mat6 H{};
  double last_cost = 0;
  int n_obs = 0;
  auto run = [&]() {
    Rigid T = sol.pose;
    double lambda = 1e-3;
    auto cost_of = [&](const Rigid& Tt, int& n) {
      double c = 0; n = 0;
      for (size_t i = 0; i < meas.size(); ++i) {
        if (!use[i]) continue;
        cv::Vec2d q;
        if (!ev.pred(i, Tt, q)) { c += 1e4; ++n; continue; }
        const double r = std::hypot(meas[i].u - q[0], meas[i].v - q[1]);
        c += meas[i].wv * (r <= p.huber_px ? r * r : p.huber_px * (2 * r - p.huber_px)) / (p.sigma_px * p.sigma_px);
        ++n;
      }
      return c;
    };
    double cost = cost_of(T, n_obs);
    for (int it = 0; it < p.max_iter; ++it) {
      Mat6 A{}; Vec6 g{};
      for (size_t i = 0; i < meas.size(); ++i) {
        if (!use[i]) continue;
        cv::Vec2d q0;
        if (!ev.pred(i, T, q0)) continue;
        const double r[2] = {meas[i].u - q0[0], meas[i].v - q0[1]};
        const double rn = std::hypot(r[0], r[1]);
        const double w = meas[i].wv * (rn <= p.huber_px ? 1.0 : p.huber_px / rn) / (p.sigma_px * p.sigma_px);
        double J[2][6];
        for (int k = 0; k < 6; ++k) {
          Vec6 d{}; d[k] = steps[k];
          cv::Vec2d q1;
          if (!ev.pred(i, apply_delta(T, d), q1)) q1 = q0;
          J[0][k] = (q1[0] - q0[0]) / steps[k];
          J[1][k] = (q1[1] - q0[1]) / steps[k];
        }
        for (int a = 0; a < 6; ++a) {
          g[a] += w * (J[0][a] * r[0] + J[1][a] * r[1]);
          for (int b = 0; b < 6; ++b) A[a][b] += w * (J[0][a] * J[0][b] + J[1][a] * J[1][b]);
        }
      }
      H = A;
      bool improved = false;
      for (int tries = 0; tries < 6; ++tries) {
        Mat6 Ad = A;
        for (int k = 0; k < 6; ++k) Ad[k][k] += lambda * std::max(A[k][k], 1e-9);
        Vec6 d{};
        if (!solve6(Ad, g, d)) { lambda *= 10; continue; }
        const Rigid Tn = apply_delta(T, d);
        int n2;
        const double c2 = cost_of(Tn, n2);
        if (c2 < cost) {
          T = Tn; cost = c2; lambda = std::max(lambda * 0.2, 1e-9); improved = true;
          double mag = 0;
          for (int k = 0; k < 3; ++k) mag += std::abs(d[size_t(k)]);
          for (int k = 3; k < 6; ++k) mag += std::abs(d[size_t(k)]) * 0.01;   // 1 mm ~ 0.01 rad here
          if (mag < 1e-8) it = p.max_iter;
          break;
        }
        lambda *= 10;
      }
      if (!improved) break;
    }
    sol.pose = T;
    last_cost = cost;
  };

  run();
  for (int pass = 0; pass < 2; ++pass) {   // drop what is off by more than reject_px, refit
    bool dropped = false;
    int left = 0;
    for (size_t i = 0; i < meas.size(); ++i) {
      if (!use[i]) continue;
      cv::Vec2d q;
      const bool ok = ev.pred(i, sol.pose, q);
      const double r = ok ? std::hypot(meas[i].u - q[0], meas[i].v - q[1]) : 1e9;
      if (r > p.reject_px) { use[i] = 0; dropped = true; } else ++left;
    }
    if (left < 4) return sol;
    if (!dropped) break;
    run();
  }
  double sum2 = 0;
  int n = 0;
  for (size_t i = 0; i < meas.size(); ++i) {
    cv::Vec2d q;
    if (!ev.pred(i, sol.pose, q)) continue;
    const double r = std::hypot(meas[i].u - q[0], meas[i].v - q[1]);
    sol.resid[i] = r;
    if (use[i] && r <= p.reject_px) { sol.kept[i] = 1; sum2 += r * r; ++n; ++sol.n_used[meas[i].cam]; }
  }
  if (n < 4) return sol;
  sol.rms_px = std::sqrt(sum2 / n);
  Mat6 inv;
  const double scale = std::max(1.0, sol.rms_px * sol.rms_px / (p.sigma_px * p.sigma_px));
  if (invert6(H, inv)) {
    for (int a = 0; a < 6; ++a) for (int b = 0; b < 6; ++b) sol.cov(a, b) = inv[a][b] * scale;
    sol.ok = true;
  }
  (void)last_cost; (void)n_obs;
  return sol;
}
}  // namespace scanner
