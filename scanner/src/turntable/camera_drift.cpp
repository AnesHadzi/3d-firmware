#include "turntable/camera_drift.hpp"
#include <algorithm>
#include <cmath>
#include <set>
#include <opencv2/core.hpp>
namespace scanner {
namespace {
constexpr double kStepRad = 1e-5, kStepMm = 1e-3;   // numeric derivatives
constexpr double kNoisePx = 0.1;
constexpr size_t kMinDotsPerCamera = 8;
double turn_prior() { const double s = kNoisePx / (kCam1TurnSigmaDeg * CV_PI / 180); return s * s; }
Rigid moved(const Rigid& T, const cv::Vec3d& w, const cv::Vec3d& t) { return Rigid{rot_exp(w) * T.R, T.t + t}; }
cv::Vec3d unit(int k, double s) { cv::Vec3d v(0, 0, 0); v[k] = s; return v; }
double weight(const DotMeas& d, double r, const SolveParams& p) { return d.wv * (r > p.huber_px ? p.huber_px / r : 1.0); }

// One measurement: residual and its derivatives by pose (rotation, shift), camera 1's turn and, if asked, the dot.
struct Row { cv::Vec2d r; cv::Matx<double, 2, 6> pose; cv::Matx<double, 2, 3> turn, dot; };
struct Cameras { StereoModel now, stepped[3]; };
Cameras cameras_at(const StereoModel& m, const cv::Vec3d& turn) {
  Cameras c;
  c.now = turn_cam1(m, turn);
  for (int k = 0; k < 3; ++k) c.stepped[k] = turn_cam1(c.now, unit(k, kStepRad));
  return c;
}
bool residual(const StereoModel& m, const TableDot& dot, const DotMeas& d, const Rigid& T, const SolveParams& p, cv::Vec2d& r) {
  cv::Vec2d q;
  if (!predict_dot_pixel(m, d.cam, dot, T, p.rim_samples, q)) return false;
  r = cv::Vec2d(d.u, d.v) - q;
  return true;
}
bool linearize(const Cameras& c, const TableDot& dot, const DotMeas& d, const Rigid& T, const SolveParams& p, bool with_dot, Row& row) {
  if (!residual(c.now, dot, d, T, p, row.r)) return false;
  auto column = [&](auto& J, int k, const StereoModel& m, const TableDot& at, const Rigid& pose, double step) {
    cv::Vec2d r;
    if (!residual(m, at, d, pose, p, r)) return false;
    J(0, k) = (row.r[0] - r[0]) / step;   // of the prediction
    J(1, k) = (row.r[1] - r[1]) / step;
    return true;
  };
  row.turn = cv::Matx<double, 2, 3>::zeros();
  for (int k = 0; k < 3; ++k) {
    if (!column(row.pose, k, c.now, dot, moved(T, unit(k, kStepRad), {0, 0, 0}), kStepRad)) return false;
    if (!column(row.pose, k + 3, c.now, dot, moved(T, {0, 0, 0}, unit(k, kStepMm)), kStepMm)) return false;
    if (d.cam == 1 && !column(row.turn, k, c.stepped[k], dot, T, kStepRad)) return false;
    if (with_dot) {
      TableDot e = dot;
      e.X[k] += kStepMm;
      if (!column(row.dot, k, c.now, e, T, kStepMm)) return false;
    }
  }
  return true;
}
cv::Vec3d turn_after(const cv::Vec3d& turn, const cv::Vec3d& step) { return rot_log(rot_exp(step) * rot_exp(turn)); }
}  // namespace

StereoModel turn_cam1(const StereoModel& m, const cv::Vec3d& turn) {
  StereoModel out = m;
  const cv::Matx33d E = rot_exp(turn);
  out.R = E * m.R;
  out.T = E * m.T;
  return out;
}

StationFit fit_station(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, const Rigid& init, const SolveParams& p) {
  StationFit out;
  out.pose = init;
  std::vector<char> use(meas.size(), 1);
  auto enough = [&] {
    std::set<int> seen[2];
    for (size_t i = 0; i < meas.size(); ++i) if (use[i]) seen[meas[i].cam].insert(meas[i].idx);
    return seen[0].size() >= kMinDotsPerCamera && seen[1].size() >= kMinDotsPerCamera;
  };
  // The prior stands for one look at the dots, however many frames there are.
  std::set<std::pair<int, int>> different;
  for (const DotMeas& d : meas) different.insert({d.cam, d.idx});
  const double prior = different.empty() ? 0 : turn_prior() * double(meas.size()) / double(different.size());
  Rigid T = init;
  cv::Vec3d turn(0, 0, 0);
  for (int pass = 0; pass < 3; ++pass) {   // fit, drop what is far off, fit again
    if (!enough()) return out;
    for (int it = 0; it < p.max_iter; ++it) {
      const Cameras c = cameras_at(m, turn);
      cv::Matx<double, 9, 9> A = cv::Matx<double, 9, 9>::zeros();
      cv::Vec<double, 9> g = cv::Vec<double, 9>::all(0), dx;
      for (size_t i = 0; i < meas.size(); ++i) {
        Row row;
        if (!use[i] || !linearize(c, table.dots[size_t(meas[i].idx)], meas[i], T, p, false, row)) continue;
        const double w = weight(meas[i], cv::norm(row.r), p);
        cv::Matx<double, 2, 9> J;
        for (int a = 0; a < 2; ++a) {
          for (int k = 0; k < 6; ++k) J(a, k) = row.pose(a, k);
          for (int k = 0; k < 3; ++k) J(a, 6 + k) = row.turn(a, k);
        }
        A += w * (J.t() * J);
        g += w * (J.t() * row.r);
      }
      for (int k = 0; k < 3; ++k) { A(6 + k, 6 + k) += prior; g[6 + k] -= prior * turn[k]; }
      if (!cv::solve(A, g, dx, cv::DECOMP_CHOLESKY)) return out;
      T = moved(T, {dx[0], dx[1], dx[2]}, {dx[3], dx[4], dx[5]});
      turn = turn_after(turn, {dx[6], dx[7], dx[8]});
      if (std::hypot(cv::norm(cv::Vec3d(dx[0], dx[1], dx[2])), cv::norm(cv::Vec3d(dx[6], dx[7], dx[8]))) < 1e-8 &&
          cv::norm(cv::Vec3d(dx[3], dx[4], dx[5])) < 1e-6) break;
    }
    const StereoModel now = turn_cam1(m, turn);
    double sum2 = 0;
    out.used = 0;
    bool changed = false;
    for (size_t i = 0; i < meas.size(); ++i) {
      cv::Vec2d r;
      const bool good = residual(now, table.dots[size_t(meas[i].idx)], meas[i], T, p, r) && cv::norm(r) <= p.reject_px;
      changed |= good != bool(use[i]);
      use[i] = good;
      if (good) { sum2 += r.dot(r); ++out.used; }
    }
    out.rms_px = out.used ? std::sqrt(sum2 / out.used) : 0;
    if (!changed) break;
  }
  if (!enough() || !(cv::norm(turn) * 180 / CV_PI <= kMaxCam1TurnDeg)) return out;
  out.ok = true;
  out.pose = T;
  out.cam1_turn = turn;
  return out;
}

void fit_turn(const StereoModel& m, DotTable& table, std::vector<Rigid>& poses, const std::vector<std::vector<DotMeas>>& meas,
              cv::Vec3d& cam1_turn, const SolveParams& p, bool turn_camera) {
  constexpr double kDotDamping = 0.04;   // a dot seen only at a slant or by one camera must not run along its line of sight
  const int N = int(table.dots.size()), G = 3 * N + 3;   // dots, then camera 1's turn; the poses are eliminated frame by frame
  for (int it = 0; it < 15; ++it) {
    const Cameras c = cameras_at(m, cam1_turn);
    cv::Mat_<double> S = cv::Mat_<double>::zeros(G, G), g = cv::Mat_<double>::zeros(G, 1), dx;
    std::vector<cv::Mat_<double>> back(poses.size());   // per frame: pose step = back(:, 0) - back(:, 1..) * dx
    for (size_t f = 0; f < poses.size(); ++f) {
      cv::Mat_<double> P = cv::Mat_<double>::eye(6, 6) * 1e-9, W = cv::Mat_<double>::zeros(6, G + 1);   // W: gradient, then the coupling
      int n = 0;
      for (const DotMeas& d : meas[f]) {
        Row row;
        if (!linearize(c, table.dots[size_t(d.idx)], d, poses[f], p, true, row)) continue;
        const double e = cv::norm(row.r);
        if (e > p.reject_px) continue;
        ++n;
        const double w = weight(d, e, p);
        const int at[6] = {3 * d.idx, 3 * d.idx + 1, 3 * d.idx + 2, 3 * N, 3 * N + 1, 3 * N + 2};
        cv::Matx<double, 2, 6> J;
        for (int a = 0; a < 2; ++a) for (int k = 0; k < 3; ++k) { J(a, k) = row.dot(a, k); J(a, 3 + k) = turn_camera ? row.turn(a, k) : 0; }
        const auto PP = w * (row.pose.t() * row.pose), PG = w * (row.pose.t() * J), GG = w * (J.t() * J);
        const auto gp = w * (row.pose.t() * row.r), gg = w * (J.t() * row.r);
        for (int a = 0; a < 6; ++a) {
          W(a, 0) += gp(a);
          g(at[a], 0) += gg(a);
          for (int b = 0; b < 6; ++b) { P(a, b) += PP(a, b); W(a, 1 + at[b]) += PG(a, b); S(at[a], at[b]) += GG(a, b); }
        }
      }
      if (n < 4 || !cv::solve(P, W, back[f], cv::DECOMP_CHOLESKY)) { back[f] = cv::Mat_<double>::zeros(6, G + 1); continue; }
      const cv::Mat C = W.colRange(1, G + 1);
      S -= C.t() * back[f].colRange(1, G + 1);
      g -= C.t() * back[f].col(0);
    }
    for (int k = 0; k < 3 * N; ++k) S(k, k) += kDotDamping;
    for (int k = 0; k < 3; ++k) { S(3 * N + k, 3 * N + k) += turn_prior(); g(3 * N + k, 0) -= turn_prior() * cam1_turn[k]; }
    if (!cv::solve(S, g, dx, cv::DECOMP_CHOLESKY)) return;
    double largest = 0;
    for (int i = 0; i < N; ++i)
      for (int k = 0; k < 3; ++k) { table.dots[size_t(i)].X[k] += dx(3 * i + k, 0); largest = std::max(largest, std::abs(dx(3 * i + k, 0))); }
    cam1_turn = turn_after(cam1_turn, {dx(3 * N, 0), dx(3 * N + 1, 0), dx(3 * N + 2, 0)});
    for (size_t f = 0; f < poses.size(); ++f) {
      const cv::Mat_<double> s = back[f].col(0) - back[f].colRange(1, G + 1) * dx;
      poses[f] = moved(poses[f], {s(0, 0), s(1, 0), s(2, 0)}, {s(3, 0), s(4, 0), s(5, 0)});
    }
    if (largest < 1e-4) break;
  }
}
}  // namespace scanner
