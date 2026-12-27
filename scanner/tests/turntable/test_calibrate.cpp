#include <gtest/gtest.h>
#include <chrono>
#include <cstdio>
#include <fstream>
#include "calib/calib_file.hpp"
#include "turntable/pose_solve.hpp"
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
  // every dot of every stored frame is on record, and the record says the same error as the calibration
  ASSERT_EQ(cal.dot_log().size(), size_t(c.frames));
  double sum2 = 0; long n = 0;
  for (const auto& frame : cal.dot_log()) for (const DotSight& d : frame) if (d.used) { sum2 += d.du * d.du + d.dv * d.dv; ++n; }
  ASSERT_GT(n, 1000);
  EXPECT_NEAR(std::sqrt(sum2 / double(n)), c.rms_px, 0.02);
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

TEST(TurntableCalib, DoesNotHideAWrongCameraModel) {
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
  // Nothing corrects for it: the calibration refuses, or reports a dot error well above a good rig's 0.15 px.
  try {
    const TurntableCalib c = cal.finish();
    std::printf("wrong camera model: dot rms %.3f px\n", c.rms_px);
    EXPECT_GT(c.rms_px, 0.3);
  } catch (const CalibError& e) {
    std::printf("wrong camera model refused: %s\n", e.what());
  }
}

// Every 4th frame of a calibration that the scanner refused (0.76 px, 2026-12-25): the poses the tracker had from the
// CAD table led the fit to a wrong answer, although the same dots fit to 0.34 px.
TEST(TurntableCalib, ARecordedTurnDoesNotDependOnTheTrackersStartingPoses) {
  const std::string dir = SCANNER_TEST_DATA "/turntable/";
  const StereoModel m = load_calib(dir + "calib.json").model;
  const DotTable nominal = nominal_table({});
  std::vector<Rigid> start;
  std::ifstream pf(dir + "start_poses.txt");
  for (double r[6]; pf >> r[0] >> r[1] >> r[2] >> r[3] >> r[4] >> r[5];) start.push_back({rot_exp({r[0], r[1], r[2]}), {r[3], r[4], r[5]}});
  ASSERT_GT(start.size(), 60u);
  std::vector<std::vector<DotMeas>> frames(start.size());
  std::ifstream df(dir + "dots.csv");
  std::string line;
  std::getline(df, line);
  while (std::getline(df, line)) {
    int f, cam, dot; double u, v;
    ASSERT_EQ(std::sscanf(line.c_str(), "%d,%d,%d,%lf,%lf", &f, &cam, &dot, &u, &v), 5);
    const double w = std::clamp(dot_view_cos(m, cam, nominal.dots[size_t(dot)], start[size_t(f)]) / TrackParams{}.full_weight_cos, 0.05, 1.0);
    frames[size_t(f)].push_back({cam, dot, u, v, 1, w * w});
  }
  TurntableCalibrator cal(m);
  for (size_t k = 0; k < start.size(); ++k) cal.add_record(start[k], frames[k]);
  const TurntableCalib c = cal.finish(0, 40);
  ASSERT_TRUE(c.disc_on_axis.has_value());   // the model turn axis + disc explains every frame of the recorded turn
  EXPECT_LT(c.play_mm, 1.0);
  EXPECT_LT(c.rms_px, 0.4);
  EXPECT_NEAR(c.ring_radius_mm, 87.08, 0.2);
  // Slanted dots must count enough: the pose from the left half of a frame's dots and the pose from the right half
  // describe the same disc, so they have to agree.
  double sum2 = 0; long n = 0;
  for (size_t k = 0; k < start.size(); ++k) {
    std::vector<double> u[2];
    for (const DotMeas& d : frames[k]) u[d.cam].push_back(d.u);
    for (auto& x : u) std::sort(x.begin(), x.end());
    std::vector<DotMeas> left, right;
    for (const DotMeas& d : frames[k]) (d.u < u[d.cam][u[d.cam].size() / 2] ? left : right).push_back(d);
    const PoseSolution all = solve_pose(m, c.table, frames[k], start[k], SolveParams{});
    const Rigid init = all.ok ? all.pose : start[k];
    const PoseSolution a = solve_pose(m, c.table, left, init, SolveParams{}), b = solve_pose(m, c.table, right, init, SolveParams{});
    if (!a.ok || !b.ok) continue;
    for (double r : {0.0, 50.0})
      for (int j = 0; j < 8; ++j)
        for (double z : {0.0, 40.0, 80.0}) {   // where an object sits
          const cv::Vec3d p(r * std::cos(j * CV_PI / 4), r * std::sin(j * CV_PI / 4), z), e = a.pose * p - b.pose * p;
          sum2 += e.dot(e); ++n;
        }
  }
  ASSERT_GT(n, 0);
  const double apart_mm = std::sqrt(sum2 / double(n));
  std::printf("left half against right half: %.3f mm\n", apart_mm);
  EXPECT_LT(apart_mm, 0.28);   // 0.30 mm with full_weight_cos 0.7, 0.25 with 0.4
}

TEST(TurntableCalib, StoresWhereTheDiscSitsOffTheAxisAndLaterPosesUseIt) {
  const StereoModel m = testrig::stereo();
  const DotTable table = nominal_table({});
  const Rigid off{cv::Matx33d::eye(), {2.0, 1.0, 0}};
  auto frame = [&](int cam, double th, uint64_t seed) { DotRender r; r.seed = seed; return testrig::render(m, cam, testrig::tt_pose(th) * off, table, r); };
  TurntableCalibrator cal(m);
  int64_t ts = 0;
  for (double th = 0; th <= 380; th += 2.0) cal.add(frame(0, th, uint64_t(th) * 10 + 1), frame(1, th, uint64_t(th) * 10 + 8), ts += 33'333'333);
  const TurntableCalib c = cal.finish();
  EXPECT_NEAR(cv::norm(c.center_offset_mm), std::sqrt(5.0), 0.05);
  // Two searches that know nothing of each other agree on the turn between them.
  auto theta = [&](double th) {
    TurntableTracker tr(m, c.table, c.rig_from_axis.inverse());
    tr.set_center_offset(c.center_offset_mm);
    const Rigid pred;
    const PoseEstimate e = tr.update(1, pred, true, tr.observe(0, frame(0, th, 5), pred, true), tr.observe(1, frame(1, th, 6), pred, true));
    EXPECT_TRUE(e.valid) << th;
    return e.axis.theta_deg;
  };
  const double first = theta(20);
  for (double th : {110.0, 200.0, 290.0}) EXPECT_NEAR(std::remainder(theta(th) - first - (th - 20), 360.0), 0, 0.1) << th;
}
