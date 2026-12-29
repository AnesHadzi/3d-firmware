#include <gtest/gtest.h>
#include <cstdio>
#include "common/errors.hpp"
#include "rig_fixture.hpp"
#include "turntable/camera_drift.hpp"
#include "turntable/pose_measure.hpp"
#include "turntable/turntable_calib.hpp"
using namespace scanner;
namespace {
constexpr double kDeg = 180 / CV_PI;
const cv::Vec3d kDrift = cv::Vec3d(-0.007, -0.056, 0.048) * (1 / kDeg);   // measured on the scanner, 2026-12-28, 5 min after power-on
// The dots both cameras see, with noise.
std::vector<DotMeas> look(const StereoModel& m, const DotTable& t, const Rigid& T, cv::RNG& rng, double noise = 0.1) {
  std::vector<DotMeas> out;
  for (int cam = 0; cam < 2; ++cam)
    for (size_t i = 0; i < t.dots.size(); ++i) {
      cv::Vec2d q;
      if (dot_view_cos(m, cam, t.dots[i], T) < 0.3 || !predict_dot_pixel(m, cam, t.dots[i], T, 8, q)) continue;
      if (q[0] < 20 || q[1] < 20 || q[0] > 1436 || q[1] > 1068) continue;
      out.push_back({cam, int(i), q[0] + rng.gaussian(noise), q[1] + rng.gaussian(noise)});
    }
  return out;
}
double apart_deg(const Rigid& a, const Rigid& b) { return cv::norm(rot_log(a.R.t() * b.R)) * kDeg; }
}  // namespace

TEST(CameraDrift, ADotIsPredictedAtTheMiddleOfItsPicture) {
  const StereoModel m = testrig::stereo();
  DotTable t = nominal_table({});
  const Rigid T = testrig::tt_pose(0);
  double old = 0;
  for (int i : {50, 54, 60}) {
    TableDot d = t.dots[size_t(i)];
    d.radius = 8;   // four times the real one: the shift grows with the square
    std::vector<cv::Vec3d> rim;
    dot_rim(d, 720, rim);
    std::vector<cv::Vec2d> p;
    for (const auto& X : rim) { cv::Vec2d q; ASSERT_TRUE(project_pixel(m.cam0, T * X, q)); p.push_back(q); }
    double a = 0; cv::Vec2d c(0, 0);
    for (size_t k = 0; k < p.size(); ++k) {
      const cv::Vec2d u = p[k] - p[0], v = p[(k + 1) % p.size()] - p[0];
      const double x = u[0] * v[1] - v[0] * u[1];
      a += x; c += (u + v) * x;
    }
    const cv::Vec2d middle = p[0] + c * (1 / (3 * a));
    cv::Vec2d got, center;
    ASSERT_TRUE(predict_dot_pixel(m, 0, d, T, 8, got));
    ASSERT_TRUE(project_pixel(m.cam0, T * d.X, center));
    old = std::max(old, cv::norm(middle - center));
    EXPECT_LT(cv::norm(got - middle), 0.16) << i;   // 0.01 px for a real dot: the error grows with the square of its size
  }
  EXPECT_GT(old, 1.0);
}

TEST(CameraDrift, AStationFindsTheTurnOfCamera1AndTheRightPose) {
  const StereoModel calibrated = testrig::stereo(), now = turn_cam1(calibrated, kDrift);
  const DotTable t = nominal_table({});
  cv::RNG rng(3);
  const Rigid T = testrig::tt_pose(25, {0.002, -0.001, 0}, {1, 0.5, -0.2});
  std::vector<DotMeas> meas;
  for (int f = 0; f < 10; ++f) for (const DotMeas& d : look(now, t, T, rng)) meas.push_back(d);
  const PoseSolution fixed = solve_pose(calibrated, t, meas, testrig::tt_pose(25), {});
  const StationFit s = fit_station(calibrated, t, meas, fixed.pose, {});
  ASSERT_TRUE(s.ok);
  std::printf("pose off: cameras as calibrated %.3f deg %.3f mm, camera 1 turned %.3f deg %.3f mm; rms %.2f -> %.2f px\n",
              apart_deg(T, fixed.pose), cv::norm(T.t - fixed.pose.t), apart_deg(T, s.pose), cv::norm(T.t - s.pose.t), fixed.rms_px, s.rms_px);
  EXPECT_LT(cv::norm(s.cam1_turn - kDrift) * kDeg, 0.004);
  EXPECT_LT(apart_deg(T, s.pose), 0.01);
  EXPECT_LT(cv::norm(T.t - s.pose.t), 0.02);
  EXPECT_GT(apart_deg(T, fixed.pose), 0.05);
  EXPECT_LT(s.rms_px, 0.16);
}

TEST(CameraDrift, CamerasThatStandStillStay) {
  const StereoModel m = testrig::stereo();
  const DotTable t = nominal_table({});
  cv::RNG rng(4);
  const Rigid T = testrig::tt_pose(70);
  const StationFit s = fit_station(m, t, look(m, t, T, rng), testrig::tt_pose(70.1), {});
  ASSERT_TRUE(s.ok);
  EXPECT_LT(cv::norm(s.cam1_turn) * kDeg, 0.012);
}

TEST(CameraDrift, NeedsDotsInBothCamerasAndRefusesMovedCameras) {
  const StereoModel m = testrig::stereo();
  const DotTable t = nominal_table({});
  cv::RNG rng(5);
  const Rigid T = testrig::tt_pose(0);
  std::vector<DotMeas> one;
  for (const DotMeas& d : look(m, t, T, rng)) if (d.cam == 0) one.push_back(d);
  EXPECT_FALSE(fit_station(m, t, one, T, {}).ok);
  SolveParams wide;
  wide.reject_px = 100; wide.huber_px = 100;
  EXPECT_FALSE(fit_station(m, t, look(turn_cam1(m, {0, 0.02, 0}), t, T, rng), T, wide).ok);   // 1.1 deg
}

TEST(CameraDrift, TheTurntableCalibrationFindsItAndTheTrueDots) {
  const StereoModel calibrated = testrig::stereo(), now = turn_cam1(calibrated, kDrift);
  DotTable truth = nominal_table({});
  cv::RNG rng(6);
  for (auto& d : truth.dots) d.X += cv::Vec3d(rng.gaussian(0.1), rng.gaussian(0.1), rng.gaussian(0.05));
  TurntableCalibrator cal(calibrated);
  for (double th = 0; th < 360; th += 6) {
    const Rigid T = testrig::tt_pose(th);
    cal.add_record(T, look(now, truth, T, rng));
  }
  const TurntableCalib c = cal.finish(0, 40);
  EXPECT_TRUE(c.cam1_fitted);
  EXPECT_LT(cv::norm(c.cam1_turn - kDrift) * kDeg, 0.004);
  double sum2 = 0;   // distances between dots do not depend on the table's frame
  int n = 0;
  for (size_t i = 0; i < 72; ++i)
    for (size_t j = i + 1; j < 72; ++j) {
      const double e = cv::norm(c.table.dots[i].X - c.table.dots[j].X) - cv::norm(truth.dots[i].X - truth.dots[j].X);
      sum2 += e * e; ++n;
    }
  std::printf("calibration: rms %.3f px, dot distances off by %.4f mm\n", c.rms_px, std::sqrt(sum2 / n));
  EXPECT_LT(std::sqrt(sum2 / n), 0.02);
  EXPECT_LT(c.rms_px, 0.16);
}

TEST(CameraDrift, ThePoseFileCarriesTheTurn) {
  PoseMeasurement m;
  m.ok = true;
  m.cam1_turn = kDrift;
  EXPECT_LT(cv::norm(cam1_turn_from_json(pose_to_json(m)) - kDrift), 1e-12);
  EXPECT_EQ(cv::norm(cam1_turn_from_json(nlohmann::json::object())), 0);   // a file of an older version
}
