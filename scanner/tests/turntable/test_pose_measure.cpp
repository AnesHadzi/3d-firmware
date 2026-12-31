#include <gtest/gtest.h>
#include <cmath>
#include "turntable/pose_measure.hpp"
using namespace scanner;
namespace {
constexpr double kRad = CV_PI / 180;
Rigid pose_of(double turn_deg, double tx_deg, double ty_deg, cv::Vec3d shift) {
  return Rigid{rot_exp({tx_deg * kRad, ty_deg * kRad, 0}) * rot_exp({0, 0, turn_deg * kRad}), shift};
}
PoseEstimate est(const Rigid& p, bool valid = true, bool acquired = false) {
  PoseEstimate e;
  e.valid = valid; e.acquired = acquired; e.pose = p; e.rms_px = 0.4; e.n_used[0] = 24; e.n_used[1] = 22; e.dots = 30; e.arc_deg = 200;
  return e;
}
// A repeatable, zero-mean wiggle of size 1 (no random numbers in tests).
double wiggle(int i, int k) { return std::sin(1.7 * i + 2.3 * k) * std::cos(0.9 * i * (k + 1)); }
Rigid noisy(const Rigid& base, int i, double deg, double mm) {
  Rigid p = base;
  p.R = rot_exp({deg * kRad * wiggle(i, 0), deg * kRad * wiggle(i, 1), deg * kRad * wiggle(i, 2)}) * base.R;
  p.t += cv::Vec3d(mm * wiggle(i, 3), mm * wiggle(i, 4), mm * wiggle(i, 5));
  return p;
}
double angle_between(const Rigid& a, const Rigid& b) { return cv::norm(rot_log(a.R.t() * b.R)) / kRad; }
}  // namespace

TEST(MedianPose, IgnoresAnOutlier) {
  const Rigid truth = pose_of(37, 0.8, -0.5, {0.3, -0.2, 0.25});
  std::vector<Rigid> v;
  for (int i = 0; i < 9; ++i) v.push_back(noisy(truth, i, 0.02, 0.02));
  v.push_back(pose_of(45, 0, 0, {5, 5, 5}));   // a bad frame
  const Rigid m = median_pose(v);
  EXPECT_LT(angle_between(m, truth), 0.03);
  EXPECT_LT(cv::norm(m.t - truth.t), 0.03);
}

TEST(PoseCollector, StillDiscGivesThePoseOfTheWindow) {
  const Rigid axis_from_rig{};
  const Rigid truth = pose_of(-122.5, 0.7, 0.4, {0.1, 0.2, 0.27});
  PoseCollector c(PoseMeasureParams{30, 0.1, 0.2}, axis_from_rig);
  for (int i = 0; i < 29; ++i) c.add(est(noisy(truth, i, 0.05, 0.05)));
  EXPECT_FALSE(c.state().ok);                      // window not full yet
  c.add(est(noisy(truth, 29, 0.05, 0.05)));
  const PoseMeasurement m = c.state();
  ASSERT_TRUE(m.ok);
  EXPECT_EQ(m.frames, 30);
  EXPECT_LT(angle_between(m.pose, truth), 0.02);
  EXPECT_LT(cv::norm(m.pose.t - truth.t), 0.02);
  EXPECT_NEAR(m.axis.theta_deg, -122.5, 0.02);
  EXPECT_NEAR(m.axis.shift_mm[2], 0.27, 0.02);     // z included
  EXPECT_NEAR(m.spread_deg, 0.05 * 0.35, 0.03);    // rms of the wiggle, order of magnitude
  EXPECT_EQ(m.dots[0], 24); EXPECT_EQ(m.dots[1], 22);
  EXPECT_NEAR(m.rms_px, 0.4, 1e-9);
}

TEST(PoseCollector, AMovingDiscIsNotStill) {
  PoseCollector c(PoseMeasureParams{30, 0.1, 0.2}, Rigid{});
  for (int i = 0; i < 30; ++i) c.add(est(pose_of(10 + 0.02 * i, 0.5, 0, {0, 0, 0.2})));   // 0.6 deg over the window: halves differ by ~0.3 deg
  const PoseMeasurement m = c.state();
  EXPECT_FALSE(m.ok);
  EXPECT_GT(m.drift_deg, 0.2);
}

TEST(PoseCollector, ASlideOfTheShiftIsNotStill) {
  PoseCollector c(PoseMeasureParams{30, 0.1, 0.2}, Rigid{});
  for (int i = 0; i < 30; ++i) c.add(est(pose_of(10, 0.5, 0, {0.02 * i, 0, 0.2})));      // 0.6 mm over the window
  EXPECT_FALSE(c.state().ok);
  EXPECT_GT(c.state().drift_mm, 0.2);
}

TEST(PoseCollector, WindowSlidesPastTheMotion) {
  PoseCollector c(PoseMeasureParams{30, 0.1, 0.2}, Rigid{});
  for (int i = 0; i < 40; ++i) c.add(est(pose_of(10 + 0.5 * i, 0.5, 0, {0, 0, 0.2})));   // being turned by hand
  EXPECT_FALSE(c.state().ok);
  const Rigid rest = pose_of(30, 0.5, 0, {0, 0, 0.2});
  for (int i = 0; i < 30; ++i) c.add(est(noisy(rest, i, 0.03, 0.03)));                   // then still
  EXPECT_TRUE(c.state().ok);
  EXPECT_EQ(c.state().frames, 30);
}

TEST(PoseCollector, LostLockStartsOverAndFreshSearchesAreSkipped) {
  PoseCollector c(PoseMeasureParams{10, 0.1, 0.2}, Rigid{});
  const Rigid p = pose_of(5, 0.2, 0.1, {0, 0, 0.1});
  for (int i = 0; i < 8; ++i) c.add(est(p));
  EXPECT_EQ(c.size(), 8);
  c.add(est(p, true, /*acquired=*/true));
  EXPECT_EQ(c.size(), 8);                    // skipped, window kept
  c.add(est(p, /*valid=*/false));
  EXPECT_EQ(c.size(), 0);                    // lock lost: start over
  for (int i = 0; i < 10; ++i) c.add(est(p));
  EXPECT_TRUE(c.state().ok);
}

TEST(PoseFile, RoundTripsThePoseAndMeasuresTheMove) {
  PoseMeasurement m;
  m.ok = true; m.frames = 30;
  m.pose = pose_of(37.5, 0.2, -0.1, {3.5, -4.9, 0.4});
  const auto back = pose_from_json(pose_to_json(m));
  ASSERT_TRUE(back.has_value());
  EXPECT_LT(cv::norm(back->R - m.pose.R), 1e-12);
  EXPECT_LT(cv::norm(back->t - m.pose.t), 1e-12);
  m.ok = false;
  EXPECT_FALSE(pose_from_json(pose_to_json(m)).has_value());   // a measurement that did not finish is no pose
  EXPECT_FALSE(pose_from_json(nlohmann::json::object()).has_value());
  EXPECT_FALSE(read_pose_file("/nonexistent/pose.json").has_value());
  const Rigid a = pose_of(10, 0, 0, {1, 2, 3});
  const PoseMove same = pose_move(a, a);
  EXPECT_NEAR(same.deg, 0, 1e-9);
  EXPECT_NEAR(same.mm, 0, 1e-9);
  const PoseMove turned = pose_move(a, pose_of(12.5, 0, 0, {1, 2, 3}));
  EXPECT_NEAR(turned.deg, 2.5, 1e-6);
  EXPECT_NEAR(turned.mm, 0, 1e-9);
  const PoseMove slid = pose_move(a, pose_of(10, 0, 0, {1, 2, 3.5}));
  EXPECT_NEAR(slid.deg, 0, 1e-9);
  EXPECT_NEAR(slid.mm, 0.5, 1e-9);
}

TEST(PoseCollector, GivesTheDotsOfTheFramesInItsWindow) {
  PoseCollector c(PoseMeasureParams{3, 0.1, 0.2, 90}, Rigid{});
  for (int i = 0; i < 5; ++i) {
    PoseEstimate e = est(pose_of(5, 0, 0, {0, 0, 0}));
    e.found = {{0, i, 10, 20}, {1, i, 30, 40}};
    e.kept = {{0, i, 10, 20}};
    c.add(e);
  }
  const auto f = c.sightings();
  ASSERT_EQ(f.size(), 3u);   // the last three
  EXPECT_EQ(f[0].found.size(), 2u);
  EXPECT_EQ(f[0].kept.size(), 1u);
  EXPECT_EQ(f[2].found[0].idx, 4);
}

TEST(PoseCollector, DotsBunchedOnOneSideGiveNoPose) {
  const Rigid p = pose_of(5, 0.2, 0.1, {0, 0, 0.1});
  PoseCollector narrow(PoseMeasureParams{10, 0.1, 0.2, 90}, Rigid{}), wide(PoseMeasureParams{10, 0.1, 0.2, 90}, Rigid{});
  for (int i = 0; i < 10; ++i) {
    PoseEstimate e = est(p);
    wide.add(e);
    e.arc_deg = 60;
    narrow.add(e);
  }
  EXPECT_FALSE(narrow.state().ok);
  EXPECT_DOUBLE_EQ(narrow.state().arc_deg, 60);
  ASSERT_TRUE(wide.state().ok);
  EXPECT_EQ(wide.state().dot_count, 30);
  EXPECT_DOUBLE_EQ(pose_to_json(wide.state()).at("arc_deg").get<double>(), 200);
  EXPECT_EQ(pose_to_json(wide.state()).at("dot_count").get<int>(), 30);
}


TEST(PoseNoise, IsTheSpreadOfRepeatedMeasurements) {
  const Rigid a{rot_exp({0, 0, 0.001}), {0.01, 0, 0}}, b{rot_exp({0, 0, -0.001}), {-0.01, 0, 0}};
  const PoseNoise n = pose_noise(Rigid{}, {a, b, a, b});
  EXPECT_EQ(n.n, 4);
  EXPECT_NEAR(n.turn_deg, 0.001 * 180 / CV_PI, 1e-4);
  EXPECT_NEAR(n.shift_mm, 0.01, 1e-6);
  EXPECT_NEAR(n.tilt_deg, 0, 1e-6);
}

TEST(PoseCollector, KeepsTheDotsOfItsWindow) {
  PoseCollector col(PoseMeasureParams{2, 0.1, 0.2, 0}, Rigid{});
  PoseEstimate e;
  e.valid = true;
  e.kept = {{0, 3, 1, 2}};
  for (int i = 0; i < 3; ++i) col.add(e);
  ASSERT_EQ(col.measurements().size(), 2u);   // only the window
  EXPECT_EQ(col.measurements()[0].idx, 3);
}

TEST(SearchCheck, BelievesTheMotorAtOnceAndAnythingElseOnlyWhenItRepeats) {
  SearchCheck c(141.0);
  EXPECT_FALSE(c.believe(106.2));   // 7 dots off, as in a scan of 2026-12-29
  EXPECT_FALSE(c.believe(171.0));   // another wrong one starts the count again
  EXPECT_TRUE(c.believe(140.2));
  EXPECT_TRUE(SearchCheck(-179.5).believe(179.5));   // across 180
  // a gear that slipped: the disc did not turn, every search says so
  SearchCheck stuck(141.0);
  for (int i = 1; i < SearchCheck::kSame; ++i) EXPECT_FALSE(stuck.believe(165.0 + 0.1 * i));
  EXPECT_TRUE(stuck.believe(165.0));
  // nothing known: also only when it repeats, whichever of the four alike quarter turns a search takes
  SearchCheck first(std::nullopt);
  for (int i = 1; i < SearchCheck::kSame; ++i) EXPECT_FALSE(first.believe(20 + 90 * (i % 4)));
  EXPECT_TRUE(first.believe(20));
}
