#include "profile/laser_axis.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
namespace scanner {
namespace {
constexpr size_t kMinPoints = 12;           // for an angle
constexpr size_t kJudgePoints = 60;         // for telling whether a picture agrees with the axis
constexpr size_t kPlanePoints = 100;        // for a plane of its own
constexpr double kOnSheetMm = 0.15, kOnSheetShare = 0.6;
constexpr size_t kAgreeLast = 40, kAgreeMin = 10;
constexpr size_t kMinPlanes = 60, kMaxPlanes = 400;
constexpr double kMinSpan = 4 * CV_PI / 180, kMaxMedianMm = 0.06, kMaxP95Mm = 0.15;
constexpr double kWeightMm = 0.06;          // measured against other stations: points 0.1 mm off the sheet are 2x, 0.2 mm off 3x less accurate
constexpr float kDimWeight = 0.001f;         // the page drops points below 0.0005 as too dim (web/filter.js): the distance alone never puts one there
constexpr double kHalfTurn = 60 * CV_PI / 180;   // angles looked at on each side of the learned middle

struct Basis { cv::Vec3d e1, e2; };
Basis basis(const cv::Vec3d& d) {
  const cv::Vec3d h = std::abs(d[2]) < 0.9 ? cv::Vec3d(0, 0, 1) : cv::Vec3d(1, 0, 0);
  const cv::Vec3d e1 = cv::normalize(h.cross(d));
  return {e1, d.cross(e1)};
}
// Distance of X from the sheet at t = g0 + cos t g1 + sin t g2.
struct Form {
  cv::Vec3d n0, n1, n2, a; double c;
  explicit Form(const LaserAxis& ax) : a(ax.a), c(ax.c) {
    const Basis b = basis(ax.d);
    n0 = std::sin(ax.lean) * ax.d; n1 = std::cos(ax.lean) * b.e1; n2 = std::cos(ax.lean) * b.e2;
  }
  cv::Vec3d g(const cv::Vec3d& X) const { const cv::Vec3d q = X - a; return {n0.dot(q) - c, n1.dot(q), n2.dot(q)}; }
};
double at(const cv::Vec3d& g, double co, double si) { return g[0] + co * g[1] + si * g[2]; }
double median(std::vector<double> v) {
  std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end());
  return v[v.size() / 2];
}
double wrap(double t) { return std::remainder(t, 2 * CV_PI); }

// The four points of a plane against the axis: the angle that fits them best, and what is left.
double plane_angle(const Form& f, const SheetPlane& p, std::array<double, 4>& left) {
  std::array<cv::Vec3d, 4> g;
  for (size_t k = 0; k < 4; ++k) g[k] = f.g(p.p[k]);
  double t = std::atan2(p.n.dot(f.n2), p.n.dot(f.n1));
  for (int it = 0; it < 4; ++it) {
    const double co = std::cos(t), si = std::sin(t);
    double jr = 0, jj = 1e-12;
    for (const auto& q : g) { const double j = -si * q[1] + co * q[2]; jr += j * at(q, co, si); jj += j * j; }
    t -= jr / jj;
  }
  for (size_t k = 0; k < 4; ++k) left[k] = at(g[k], std::cos(t), std::sin(t));
  return t;
}
LaserAxis moved(const LaserAxis& x, const cv::Vec<double, 6>& s) {
  LaserAxis o = x;
  const Basis b = basis(x.d);
  o.d = cv::normalize(x.d + s[0] * b.e1 + s[1] * b.e2);
  o.lean = x.lean + s[2];
  o.a = x.a + s[3] * b.e1 + s[4] * b.e2;
  o.c = x.c + s[5];
  return o;
}
constexpr double kOffsetPrior = 1e-3;   // the sheet's offset and the axis' place are hard to tell apart over a narrow sweep: prefer a small offset
void residuals(const LaserAxis& ax, const std::vector<SheetPlane>& pl, std::vector<double>& r) {
  const Form f(ax);
  r.resize(pl.size() * 4 + 1);
  std::array<double, 4> left;
  for (size_t i = 0; i < pl.size(); ++i) { plane_angle(f, pl[i], left); std::copy(left.begin(), left.end(), r.begin() + long(4 * i)); }
  r.back() = kOffsetPrior * ax.c;
}
double cost_of(const std::vector<double>& r) {   // soft L1, 0.05 mm
  double s = 0;
  for (double v : r) s += std::sqrt(1 + v * v / 0.0025) - 1;
  return s;
}
std::pair<LaserAxis, double> refine(LaserAxis ax, const std::vector<SheetPlane>& pl) {
  std::vector<double> r, q;
  std::array<std::vector<double>, 6> J;
  residuals(ax, pl, r);
  double cost = cost_of(r), lambda = 1e-3;
  const std::array<double, 6> step{1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-4};
  for (int it = 0; it < 60; ++it) {
    for (int k = 0; k < 6; ++k) {
      cv::Vec<double, 6> s = cv::Vec<double, 6>::all(0);
      s[k] = step[size_t(k)];
      residuals(moved(ax, s), pl, q);
      J[size_t(k)].resize(r.size());
      for (size_t i = 0; i < r.size(); ++i) J[size_t(k)][i] = (q[i] - r[i]) / step[size_t(k)];
    }
    cv::Matx<double, 6, 6> A = cv::Matx<double, 6, 6>::zeros();
    cv::Vec<double, 6> b = cv::Vec<double, 6>::all(0);
    for (size_t i = 0; i < r.size(); ++i) {
      const double w = 1 / std::sqrt(1 + r[i] * r[i] / 0.0025);
      for (int x = 0; x < 6; ++x) {
        b[x] -= w * J[size_t(x)][i] * r[i];
        for (int y = 0; y < 6; ++y) A(x, y) += w * J[size_t(x)][i] * J[size_t(y)][i];
      }
    }
    bool better = false;
    double gain = 0;
    for (int tries = 0; tries < 8 && !better; ++tries) {
      cv::Matx<double, 6, 6> D = A;
      for (int x = 0; x < 6; ++x) D(x, x) += lambda * A(x, x) + 1e-12;
      cv::Vec<double, 6> s;
      if (cv::solve(D, b, s, cv::DECOMP_SVD)) {
        const LaserAxis n = moved(ax, s);
        residuals(n, pl, q);
        const double c = cost_of(q);
        if (c < cost) { gain = cost - c; cost = c; ax = n; r = q; better = true; lambda = std::max(lambda * 0.2, 1e-9); }
      }
      if (!better) lambda *= 10;
    }
    if (!better || gain < 1e-7 * cost) break;
  }
  ax.a -= ax.d * ax.a.dot(ax.d);
  return {ax, cost};
}
}  // namespace

double sheet_distance(const LaserAxis& ax, double t, const cv::Vec3d& X) { return at(Form(ax).g(X), std::cos(t), std::sin(t)); }

std::optional<double> sheet_angle(const LaserAxis& ax, const std::vector<ProfilePoint>& pts) {
  if (pts.size() < kMinPoints) return std::nullopt;
  const Form f(ax);
  struct Vote { double t, w; };
  std::vector<Vote> votes;
  std::vector<cv::Vec3d> g(pts.size());
  std::vector<double> lever(pts.size());
  for (size_t i = 0; i < pts.size(); ++i) {
    g[i] = f.g(cv::Vec3d(pts[i].X[0], pts[i].X[1], pts[i].X[2]));
    lever[i] = std::hypot(g[i][1], g[i][2]);
  }
  const double mid = median(lever);   // mm the sheet moves per rad
  if (!(mid > 1)) return std::nullopt;
  // Every point has one sheet (in the range) that goes through it: the angle most of them share.
  for (size_t i = 0; i < pts.size(); ++i) {
    if (lever[i] < 0.25 * mid || std::abs(g[i][0]) >= lever[i]) continue;
    const double phi = std::atan2(g[i][2], g[i][1]), dt = std::acos(-g[i][0] / lever[i]);
    for (double t : {phi + dt, phi - dt}) {
      const double off = wrap(t - ax.t_mid);
      if (std::abs(off) <= kHalfTurn) votes.push_back({ax.t_mid + off, std::sqrt(std::max(double(pts[i].weight), 1e-6))});
    }
  }
  if (votes.size() < kMinPoints) return std::nullopt;
  std::sort(votes.begin(), votes.end(), [](const Vote& a, const Vote& b) { return a.t < b.t; });
  const double width = 0.2 / mid;
  double sum = 0, best = -1, t = 0;
  for (size_t a = 0, b = 0; b < votes.size(); ++b) {
    sum += votes[b].w;
    while (votes[b].t - votes[a].t > width) sum -= votes[a++].w;
    if (sum > best) { best = sum; t = 0.5 * (votes[a].t + votes[b].t); }
  }
  for (int it = 0; it < 8; ++it) {
    const double co = std::cos(t), si = std::sin(t);
    double jr = 0, jj = 1e-12;
    for (size_t i = 0; i < pts.size(); ++i) {
      const double r = at(g[i], co, si), j = -si * g[i][1] + co * g[i][2], u = 1 + (r / kWeightMm) * (r / kWeightMm);
      const double w = std::sqrt(std::max(double(pts[i].weight), 1e-6)) / (u * u);
      jr += w * j * r; jj += w * j * j;
    }
    const double s = jr / jj;
    t -= s;
    if (std::abs(s) * mid < 1e-4) break;
  }
  return std::isfinite(t) ? std::optional<double>(t) : std::nullopt;
}

std::optional<SheetPlane> own_plane(const std::vector<ProfilePoint>& pts) {
  const size_t n = pts.size();
  if (n < kPlanePoints) return std::nullopt;
  std::vector<double> w0(n), w(n), r(n);
  for (size_t i = 0; i < n; ++i) w[i] = w0[i] = std::sqrt(std::max(double(pts[i].weight), 1e-6));
  cv::Vec3d c, ev; cv::Matx33d V;
  double s = 0;
  for (int it = 0; it < 12; ++it) {
    double sw = 0; c = {0, 0, 0};
    for (size_t i = 0; i < n; ++i) { sw += w[i]; c += w[i] * cv::Vec3d(pts[i].X[0], pts[i].X[1], pts[i].X[2]); }
    c *= 1 / sw;
    cv::Matx33d C = cv::Matx33d::zeros();
    for (size_t i = 0; i < n; ++i) {
      const cv::Vec3d q = cv::Vec3d(pts[i].X[0], pts[i].X[1], pts[i].X[2]) - c;
      for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) C(a, b) += w[i] / sw * q[a] * q[b];
    }
    cv::eigen(C, ev, V);   // rows, largest first
    const cv::Vec3d nn(V(2, 0), V(2, 1), V(2, 2));
    for (size_t i = 0; i < n; ++i) r[i] = std::abs(nn.dot(cv::Vec3d(pts[i].X[0], pts[i].X[1], pts[i].X[2]) - c));
    s = std::max(1.4826 * median(r), 0.02);
    for (size_t i = 0; i < n; ++i) { const double u = 1 + (r[i] / (2 * s)) * (r[i] / (2 * s)); w[i] = w0[i] / (u * u); }
  }
  const double across = std::sqrt(std::max(ev[1], 0.0)), along = std::sqrt(std::max(ev[0], 0.0));
  if (!(s < 0.06) || !(across > 2)) return std::nullopt;   // a straight line lies in many planes
  const cv::Vec3d e0(V(0, 0), V(0, 1), V(0, 2)), e1(V(1, 0), V(1, 1), V(1, 2));
  return SheetPlane{{c + along * e0, c - along * e0, c + across * e1, c - across * e1}, cv::Vec3d(V(2, 0), V(2, 1), V(2, 2))};
}

std::optional<LaserAxis> fit_laser_axis(const std::vector<SheetPlane>& in) {
  if (in.size() < kMinPlanes) return std::nullopt;
  std::vector<SheetPlane> pl = in;
  cv::Vec3d mean(0, 0, 0);
  for (auto& p : pl) { if (p.n.dot(pl[0].n) < 0) p.n = -p.n; mean += p.n; }
  mean *= 1.0 / double(pl.size());
  std::optional<LaserAxis> best;
  double best_cost = INFINITY;
  for (int about_mean = 0; about_mean < 2; ++about_mean) {   // the axis is across all normals (no lean), or across their differences (any lean)
    cv::Matx33d C = cv::Matx33d::zeros();
    for (const auto& p : pl) {
      const cv::Vec3d q = about_mean ? p.n - mean : p.n;
      for (int a = 0; a < 3; ++a) for (int b = 0; b < 3; ++b) C(a, b) += q[a] * q[b];
    }
    cv::Vec3d ev; cv::Matx33d V;
    cv::eigen(C, ev, V);
    LaserAxis ax;
    ax.d = {V(2, 0), V(2, 1), V(2, 2)};
    ax.lean = about_mean ? std::asin(std::clamp(mean.dot(ax.d), -1.0, 1.0)) : 0;
    cv::Matx33d A = cv::Matx33d::eye() * 1e-9;   // the point nearest to all planes
    cv::Vec3d b(0, 0, 0);
    for (const auto& p : pl) {
      const double D = 0.25 * p.n.dot(p.p[0] + p.p[1] + p.p[2] + p.p[3]);
      b += D * p.n;
      for (int x = 0; x < 3; ++x) for (int y = 0; y < 3; ++y) A(x, y) += p.n[x] * p.n[y];
    }
    cv::Vec3d a;
    cv::solve(A, b, a, cv::DECOMP_SVD);
    ax.a = a - ax.d * a.dot(ax.d);
    const auto [r, cost] = refine(ax, pl);
    if (cost < best_cost) { best_cost = cost; best = r; }
  }
  const Form f(*best);
  std::vector<double> err, turn;
  std::array<double, 4> left;
  const double t0 = plane_angle(f, pl[0], left);
  for (const auto& p : pl) {
    turn.push_back(t0 + wrap(plane_angle(f, p, left) - t0));
    err.push_back(std::max({std::abs(left[0]), std::abs(left[1]), std::abs(left[2]), std::abs(left[3])}));
  }
  std::sort(err.begin(), err.end()); std::sort(turn.begin(), turn.end());
  const size_t n = pl.size(), lo = n / 50, hi = n - 1 - n / 50;
  best->t_mid = 0.5 * (turn[lo] + turn[hi]); best->t_span = turn[hi] - turn[lo];
  best->err_median_mm = err[n / 2]; best->err_p95_mm = err[n * 95 / 100]; best->planes = int(n);
  if (!(best->t_span >= kMinSpan && best->err_median_mm < kMaxMedianMm && best->err_p95_mm < kMaxP95Mm)) return std::nullopt;
  return best;
}

bool LaserSheet::trusted() const {
  const size_t good = size_t(std::count(agree_.begin(), agree_.end(), 1));
  return axis_ && agree_.size() >= kAgreeMin && 2 * good >= agree_.size();
}

int LaserSheet::check(std::vector<ProfilePoint>& pts) {
  if (!axis_ || reject_mm_ <= 0) return 0;
  const auto t = sheet_angle(*axis_, pts);
  if (!t) return 0;
  const Form f(*axis_);
  const double co = std::cos(*t), si = std::sin(*t);
  std::vector<double> d(pts.size());
  size_t on = 0, near = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    d[i] = std::abs(at(f.g(cv::Vec3d(pts[i].X[0], pts[i].X[1], pts[i].X[2])), co, si));
    on += d[i] <= kOnSheetMm; near += d[i] <= reject_mm_;
  }
  if (pts.size() >= kJudgePoints) {
    agree_.push_back(double(on) >= kOnSheetShare * double(pts.size()));
    if (agree_.size() > kAgreeLast) agree_.pop_front();
    if (agree_.size() == kAgreeLast && !trusted()) {
      std::printf("scan: the laser's axis does not fit the pictures any more: not used, learned again\n");
      if (learned_here_) { planes_.clear(); stride_ = 1; seen_ = 0; }
      axis_.reset(); agree_.clear(); learned_here_ = false;
      return 0;
    }
  }
  if (!trusted() || 2 * near < pts.size()) return 0;   // no clear sheet in this picture: left as it is
  size_t kept = 0;
  for (size_t i = 0; i < pts.size(); ++i) {
    if (d[i] > reject_mm_) continue;
    ProfilePoint p = pts[i];
    p.weight = std::max(float(p.weight / (1 + (d[i] / kWeightMm) * (d[i] / kWeightMm))), std::min(p.weight, kDimWeight));
    pts[kept++] = p;
  }
  const int dropped = int(pts.size() - kept);
  pts.resize(kept);
  return dropped;
}

void LaserSheet::learn(const std::vector<ProfilePoint>& pts) {
  if (reject_mm_ <= 0 || (axis_ && !learned_here_)) return;
  if (seen_++ % stride_) return;
  if (auto p = own_plane(pts)) planes_.push_back(*p);
  if (planes_.size() >= kMaxPlanes) {   // every second one stays, and from now on only every second picture is taken
    for (size_t i = 0; 2 * i < planes_.size(); ++i) planes_[i] = planes_[2 * i];
    planes_.resize((planes_.size() + 1) / 2);
    stride_ *= 2;
  }
}

bool LaserSheet::fit() {
  if (reject_mm_ <= 0 || (axis_ && !learned_here_)) return false;
  const auto ax = fit_laser_axis(planes_);
  if (!ax) return false;
  axis_ = ax; learned_here_ = true;
  return true;
}

void LaserSheet::load(const std::filesystem::path& file, const std::string& calib_created) {
  std::ifstream f(file);
  if (!f) return;
  try {
    const auto j = nlohmann::json::parse(f);
    if (j.at("calib_created").get<std::string>() != calib_created) return;
    LaserAxis x;
    const auto d = j.at("d").get<std::array<double, 3>>(), a = j.at("a").get<std::array<double, 3>>();
    x.d = {d[0], d[1], d[2]}; x.a = {a[0], a[1], a[2]};
    x.lean = j.at("lean").get<double>(); x.c = j.at("c").get<double>(); x.t_mid = j.at("t_mid").get<double>(); x.t_span = j.at("t_span").get<double>();
    x.err_median_mm = j.at("err_median_mm").get<double>(); x.err_p95_mm = j.at("err_p95_mm").get<double>(); x.planes = j.at("planes").get<int>();
    if (std::abs(cv::norm(x.d) - 1) > 1e-6) return;
    axis_ = x; learned_here_ = false; agree_.clear();
  } catch (const std::exception& e) {
    std::fprintf(stderr, "scan: warning: %s not usable (%s): the laser's axis is learned again\n", file.c_str(), e.what());
  }
}

void LaserSheet::save(const std::filesystem::path& file, const std::string& calib_created) const {
  if (!axis_) return;
  const LaserAxis& x = *axis_;
  const nlohmann::json j = {{"calib_created", calib_created}, {"d", {x.d[0], x.d[1], x.d[2]}}, {"lean", x.lean}, {"a", {x.a[0], x.a[1], x.a[2]}}, {"c", x.c},
                            {"t_mid", x.t_mid}, {"t_span", x.t_span}, {"err_median_mm", x.err_median_mm}, {"err_p95_mm", x.err_p95_mm}, {"planes", x.planes}};
  const std::filesystem::path tmp = file.string() + ".new";
  { std::ofstream f(tmp, std::ios::trunc); f << j.dump(2) << "\n"; if (!f.flush()) throw std::runtime_error("cannot write " + tmp.string()); }
  std::filesystem::rename(tmp, file);
}
}  // namespace scanner
