#include <gtest/gtest.h>
#include <cmath>
#include <functional>
#include <set>
#include "calib/plane_fit.hpp"
#include "calib_test_rig.hpp"
#include "common/errors.hpp"
using namespace scanner;
using namespace scanner::calibtest;

namespace {
cv::Point2d project(const CameraModel& cam, const WorldCam& w, const cv::Vec3d& Xw) {
  const cv::Vec3d Xc = w.R_wc * (Xw - w.C);
  std::vector<cv::Point3d> in{cv::Point3d(Xc[0], Xc[1], Xc[2])};
  std::vector<cv::Point2d> out;
  cv::projectPoints(in, cv::Vec3d(0, 0, 0), cv::Vec3d(0, 0, 0), cv::Mat(cam.K), cv::Mat(cam.dist), out);
  return out[0];
}
Peaks empty_peaks(int n) {
  Peaks p;
  p.axis = LineAxis::Cols;
  p.pos.assign(size_t(n), NAN); p.value.assign(size_t(n), 0.0); p.width.assign(size_t(n), 0);
  p.col.assign(size_t(n), 0); p.fwhm.assign(size_t(n), NAN); p.reason.assign(size_t(n), Reason::NoLaser);
  p.clipped.assign(size_t(n), 0);
  return p;
}
void set_peak(Peaks& p, int line, double pos) {
  p.pos[size_t(line)] = pos; p.value[size_t(line)] = 500; p.width[size_t(line)] = 3;
  p.col[size_t(line)] = int(std::lround(pos)); p.fwhm[size_t(line)] = 3.0; p.reason[size_t(line)] = Reason::Ok;
}

// One stop: the laser sheet (world X = 0, bent out of plane by bend(Y) for the smile test) hits a target along
// Z = z0 + slope * Y. Every peak is an exact projection of a point of that curve: cam0 column i (every `step`) and
// the cam1 column j nearest to the same point, each solved on the curve. (A point projecting to integer columns in
// both cameras cannot be solved for: on the symmetric rig both columns depend on Y almost identically.) The two
// peaks of a pair are then images of curve points at most ~0.1 mm apart along the curve, i.e. within the sheet.
std::pair<Peaks, Peaks> make_stop(const Rig& rig, double z0, double slope, int step,
                                  const std::function<double(double)>& bend, int* n_out = nullptr) {
  const CameraModel& c0 = rig.model.cam0;
  const CameraModel& c1 = rig.model.cam1;
  auto P = [&](double a) { return cv::Vec3d(bend(a), a, z0 + slope * a); };   // a = Y (vertical)
  // a on the curve such that the camera's column == col (Newton, numeric derivative).
  auto solve = [&](const CameraModel& c, const WorldCam& w, double col, double a) {
    for (int it = 0; it < 50; ++it) {
      const double f = project(c, w, P(a)).x - col;
      if (std::abs(f) < 1e-10) break;
      const double g = (project(c, w, P(a + 1e-3)).x - col - f) / 1e-3;
      a -= f / g;
    }
    return a;
  };
  Peaks p0 = empty_peaks(c0.size.width), p1 = empty_peaks(c1.size.width);
  std::set<int> used1;
  int n = 0;
  for (int i = 0; i < c0.size.width; i += step) {
    const double a0 = solve(c0, rig.w0, i, 0.0);
    if (std::abs(a0) > 60) continue;
    const cv::Point2d q0 = project(c0, rig.w0, P(a0));
    const int j = int(std::lround(project(c1, rig.w1, P(a0)).x));
    if (j < 0 || j >= c1.size.width || used1.count(j)) continue;
    const cv::Point2d q1 = project(c1, rig.w1, P(solve(c1, rig.w1, j, a0)));
    if (std::abs(q0.x - i) > 1e-6 || std::abs(q1.x - j) > 1e-6) continue;
    if (q0.y < 0 || q0.y > c0.size.height - 1 || q1.y < 0 || q1.y > c1.size.height - 1) continue;
    set_peak(p0, i, q0.y);
    set_peak(p1, j, q1.y);
    used1.insert(j);
    ++n;
  }
  if (n_out) *n_out = n;
  return {p0, p1};
}
// True laser plane (world X = 0) in the rig frame (= cam0 frame).
Plane true_plane(const Rig& rig) {
  Plane p;
  p.n = rig.w0.R_wc * cv::Vec3d(1, 0, 0);
  p.d = p.n.dot(rig.w0.R_wc * (cv::Vec3d(0, 0, 0) - rig.w0.C));
  if (p.d < 0) { p.n = -p.n; p.d = -p.d; }
  return p;
}
std::vector<std::pair<Peaks, Peaks>> five_stops(const Rig& rig, const std::function<double(double)>& bend, int* total) {
  const double z[5] = {-30, -15, 0, 15, 30}, s[5] = {0.3, -0.2, 0.0, 0.25, -0.3};
  std::vector<std::pair<Peaks, Peaks>> stops;
  *total = 0;
  for (int k = 0; k < 5; ++k) {
    int n = 0;
    stops.push_back(make_stop(rig, z[k], s[k], 6, bend, &n));
    *total += n;
  }
  return stops;
}
ProfileConfig cols_cfg() {   // the synthetic peaks here are one per column
  ProfileConfig c;
  c.line_axis = LineAxis::Cols;
  return c;
}
}  // namespace

TEST(PlaneFit, RecoversPlaneFromFiveStops) {
  const Rig rig = make_rig(true);
  int total = 0;
  const auto stops = five_stops(rig, [](double) { return 0.0; }, &total);
  ASSERT_GE(total, 300);
  const PlaneFitReport r = fit_laser_plane(rig.model, stops, cols_cfg());
  const Plane t = true_plane(rig);
  const double sgn = r.plane.n.dot(t.n) < 0 ? -1.0 : 1.0;
  std::printf("%sgenerated %d points, fitted %d\n", r.text.c_str(), total, r.n_points);
  EXPECT_GE(r.n_points, int(0.9 * total));
  EXPECT_LT(cv::norm(sgn * r.plane.n - t.n), 1e-4);
  EXPECT_NEAR(sgn * r.plane.d, t.d, 0.01);
  EXPECT_GT(r.inlier_share, 0.99);
  EXPECT_LT(r.plane.rms_mm, 0.01);
  EXPECT_EQ(r.bin_mean_mm.size(), 10u);
  EXPECT_FALSE(r.smile_warning);
  EXPECT_FALSE(r.text.empty());
}

TEST(PlaneFit, TooFewPointsThrows) {
  const Rig rig = make_rig(true);
  int n = 0;
  const auto stop = make_stop(rig, 0, 0.1, 30, [](double) { return 0.0; }, &n);
  ASSERT_LT(n, 100);
  ASSERT_GT(n, 5);
  try { fit_laser_plane(rig.model, {stop}, cols_cfg()); FAIL(); }
  catch (const CalibError& e) { EXPECT_NE(std::string(e.what()).find("100"), std::string::npos) << e.what(); }
  EXPECT_THROW(fit_laser_plane(rig.model, {}, cols_cfg()), CalibError);
}

TEST(PlaneFit, BentSheetGivesSmileWarning) {
  const Rig rig = make_rig(true);
  int total = 0;
  // Quadratic along the line, 0.1 mm at the ends (Y = +-60 mm).
  const auto stops = five_stops(rig, [](double y) { return 0.1 * (y / 60.0) * (y / 60.0); }, &total);
  ASSERT_GE(total, 300);
  const PlaneFitReport r = fit_laser_plane(rig.model, stops, cols_cfg());
  std::printf("%s", r.text.c_str());
  EXPECT_TRUE(r.smile_warning);
  EXPECT_NE(r.text.find("smile"), std::string::npos);
}
