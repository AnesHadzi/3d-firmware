#include <gtest/gtest.h>
#include <chrono>
#include "common/errors.hpp"
#include "turntable/turntable_calib.hpp"
#include "rig_fixture.hpp"
using namespace scanner;

namespace {
// Best rigid fit (Kabsch) of b onto a; returns the rms distance left.
double rigid_rms(const std::vector<cv::Vec3d>& a, const std::vector<cv::Vec3d>& b) {
  cv::Vec3d ma(0, 0, 0), mb(0, 0, 0);
  for (size_t i = 0; i < a.size(); ++i) { ma += a[i]; mb += b[i]; }
  ma *= 1.0 / double(a.size()); mb *= 1.0 / double(a.size());
  cv::Matx33d H = cv::Matx33d::zeros();
  for (size_t i = 0; i < a.size(); ++i) H += (b[i] - mb) * (a[i] - ma).t();
  cv::SVD svd{cv::Mat(H)};
  cv::Mat Rm = svd.vt.t() * svd.u.t();
  if (cv::determinant(Rm) < 0) { cv::Mat V = svd.vt.t(); V.col(2) *= -1; Rm = V * svd.u.t(); }
  cv::Matx33d R(Rm);
  double s = 0;
  for (size_t i = 0; i < a.size(); ++i) s += cv::norm((a[i] - ma) - R * (b[i] - mb)) * cv::norm((a[i] - ma) - R * (b[i] - mb));
  return std::sqrt(s / double(a.size()));
}
}  // namespace

TEST(TurntableCalib, RecoversPrintedDotErrorsAndTheAxisFromOneTurn) {
  const StereoModel m = testrig::stereo();
  DotTable truth = nominal_table({});
  cv::RNG rng(7);
  for (auto& d : truth.dots) d.X += cv::Vec3d(rng.gaussian(0.2), rng.gaussian(0.2), rng.gaussian(0.1));   // printing errors
  const DotTable nominal = nominal_table({});
  TurntableCalibrator cal(m);
  int64_t ts = 0;
  const auto t0 = std::chrono::steady_clock::now();
  for (double th = 0; th <= 380; th += 2.0) {
    const Rigid T = testrig::tt_pose(th, {0.0008 * std::sin(th * CV_PI / 180), 0.0008 * std::cos(th * CV_PI / 180), 0}, {0.1 * std::sin(th * CV_PI / 180), 0, 0});
    DotRender r; r.seed = uint64_t(th * 10) + 1;
    const Image16 a = testrig::render(m, 0, T, truth, r);
    r.seed += 7;
    const Image16 b = testrig::render(m, 1, T, truth, r);
    ts += 33'333'333;
    cal.add(a, b, ts);
  }
  std::printf("calibrator: %d frames, turn %.1f deg (%.1f s with rendering)\n", cal.frames(), cal.turn_deg(),
              std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
  const TurntableCalib c = cal.finish();
  std::vector<cv::Vec3d> A, B;
  for (size_t i = 0; i < truth.dots.size(); ++i) { A.push_back(truth.dots[i].X); B.push_back(c.table.dots[i].X); }
  const double table_rms = rigid_rms(A, B), nominal_rms = [&] { std::vector<cv::Vec3d> N; for (auto& d : nominal.dots) N.push_back(d.X); return rigid_rms(A, N); }();
  const double axis_deg = std::acos(std::min(1.0, (c.rig_from_axis.R * cv::Vec3d(0, 0, 1)).dot(testrig::tt_pose(0).R * cv::Vec3d(0, 0, 1)))) * 180 / CV_PI;
  std::printf("calib: rms %.3f px, table error %.3f mm (nominal table %.3f mm), radius %.2f, turn %.1f, tilt %.4f deg, shift %.3f mm, axis off %.4f deg\n",
              c.rms_px, table_rms, nominal_rms, c.ring_radius_mm, c.turn_deg, c.tilt_std_deg, c.shift_std_mm, axis_deg);
  EXPECT_LT(c.rms_px, 0.15);
  EXPECT_LT(table_rms, 0.05);
  EXPECT_LT(table_rms, 0.5 * nominal_rms);
  EXPECT_GT(c.turn_deg, 355);
  EXPECT_LT(axis_deg, 0.02);
  EXPECT_NEAR(c.ring_radius_mm, 87.5, 0.3);
}

TEST(TurntableCalib, RefusesAShortTurn) {
  const StereoModel m = testrig::stereo();
  const DotTable t = nominal_table({});
  TurntableCalibrator cal(m);
  int64_t ts = 0;
  for (double th = 0; th <= 60; th += 2.0) {
    const Rigid T = testrig::tt_pose(th);
    ts += 33'333'333;
    cal.add(testrig::render(m, 0, T, t), testrig::render(m, 1, T, t), ts);
  }
  EXPECT_THROW(cal.finish(), CalibError);
}

TEST(TurntableCalib, LearnsWhatTheCameraModelLeavesOver) {
  // The renderer uses the true cameras; the calibration and the tracker get a camera model that is a little off
  // (focal length 0.4 %, distortion terms), as when the board was seen in only part of the image.
  const StereoModel truth_m = testrig::stereo();
  StereoModel wrong = truth_m;
  wrong.cam0.K(0, 0) *= 1.004; wrong.cam0.K(1, 1) *= 1.004; wrong.cam0.dist[0] -= 0.02;
  wrong.cam1.K(0, 0) *= 0.997; wrong.cam1.K(1, 1) *= 0.997; wrong.cam1.dist[1] += 0.03;
  const DotTable table = nominal_table({});
  TurntableCalibrator cal(wrong);
  int64_t ts = 0;
  for (double th = 0; th <= 380; th += 2.0) {
    const Rigid T = testrig::tt_pose(th);
    DotRender r; r.seed = uint64_t(th * 10) + 1;
    const Image16 a = testrig::render(truth_m, 0, T, table, r);
    r.seed += 7;
    cal.add(a, testrig::render(truth_m, 1, T, table, r), ts += 33'333'333);
  }
  const TurntableCalib c = cal.finish();
  std::printf("field: rms %.3f px with, %.3f px without; valid %d %d\n", c.rms_px, c.rms_raw_px, c.field[0].valid, c.field[1].valid);
  ASSERT_TRUE(c.field[0].valid && c.field[1].valid);
  EXPECT_LT(c.rms_px, 0.7 * c.rms_raw_px);

  // The angle of a still-turning disc: how much does it wander as the set of visible dots changes?
  double spread[2] = {0, 0};
  for (int with = 0; with < 2; ++with) {
    TurntableTracker tr(wrong, c.table, c.rig_from_axis.inverse());
    if (with) tr.set_field(c.field[0], c.field[1]);
    std::vector<double> err;
    double first_turn = 0, th0 = 0;
    int64_t t2 = 0;
    int n = 0;
    for (double th = 10; th <= 110; th += 0.9, ++n) {
      const Rigid T = testrig::tt_pose(th);
      DotRender r; r.seed = uint64_t(th * 10) + 500;
      const Image16 a = testrig::render(truth_m, 0, T, table, r);
      r.seed += 3;
      const Image16 b = testrig::render(truth_m, 1, T, table, r);
      t2 += 33'333'333;
      const bool acq = !tr.locked();
      const Rigid pred = tr.predict(t2);
      const PoseEstimate e = tr.update(t2, pred, acq, tr.observe(0, a, pred, acq), tr.observe(1, b, pred, acq));
      if (!e.valid) continue;
      if (n == 1) { first_turn = e.turn_deg; th0 = th; }
      if (n >= 2) err.push_back((e.turn_deg - first_turn) - (th - th0));
    }
    ASSERT_GT(err.size(), 80u);
    double mean = 0, s2 = 0;
    for (double v : err) mean += v;
    mean /= double(err.size());
    for (double v : err) s2 += (v - mean) * (v - mean);
    spread[with] = std::sqrt(s2 / double(err.size()));
    std::printf("angle error vs truth (%s the field): std %.4f deg over %zu frames\n", with ? "with" : "without", spread[with], err.size());
  }
  EXPECT_LT(spread[1], 0.7 * spread[0]);
}
