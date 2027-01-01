#include <gtest/gtest.h>
#include <chrono>
#include "turntable/camera_drift.hpp"
#include "turntable/synthetic_dots.hpp"
#include "turntable/tracker.hpp"
#include "rig_fixture.hpp"
using namespace scanner;

namespace {
struct Rig {
  StereoModel m = testrig::stereo();
  DotTable table = nominal_table({});
  Rigid axis_from_rig = testrig::tt_pose(0).inverse();   // axis frame = the rig's nominal turntable frame
  TurntableTracker make() const { return TurntableTracker(m, table, axis_from_rig); }
  Image16 img(int cam, const Rigid& T, uint64_t seed = 1) const {
    DotRender r; r.seed = seed;
    return testrig::render(m, cam, T, table, r);
  }
};
double rot_err_deg(const Rigid& a, const Rigid& b) { return cv::norm(rot_log(a.R.t() * b.R)) * 180 / CV_PI; }
}  // namespace

TEST(Pose, SolveRecoversPoseFromPixelsWithin001Deg) {
  Rig r;
  const Rigid truth = testrig::tt_pose(33.0, {0.004, -0.003, 0}, {0.5, -0.3, 0.4});
  std::vector<DotMeas> meas;
  cv::RNG rng(5);
  for (int cam = 0; cam < 2; ++cam)
    for (size_t i = 0; i < r.table.dots.size(); ++i) {
      cv::Vec2d px;
      if (!dot_faces_camera(r.m, cam, r.table.dots[i], truth, 0.3) || !predict_dot_pixel(r.m, cam, r.table.dots[i], truth, 8, px)) continue;
      meas.push_back({cam, int(i), px[0] + rng.gaussian(0.05), px[1] + rng.gaussian(0.05)});
    }
  ASSERT_GE(meas.size(), 30u);
  const auto t0 = std::chrono::steady_clock::now();
  const PoseSolution s = solve_pose(r.m, r.table, meas, testrig::tt_pose(30.0), {});
  const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  ASSERT_TRUE(s.ok);
  std::printf("solve_pose: %zu meas, rms %.3f px, rot err %.4f deg, shift err %.3f mm, %.2f ms\n", meas.size(), s.rms_px,
              rot_err_deg(s.pose, truth), cv::norm(s.pose.t - truth.t), ms);
  EXPECT_LT(rot_err_deg(s.pose, truth), 0.01);
  EXPECT_LT(cv::norm(s.pose.t - truth.t), 0.1);
  EXPECT_LT(s.rms_px, 0.1);
}

TEST(Tracker, AcquiresFromScratchThenTracksARotation) {
  Rig r;
  TurntableTracker tr = r.make();
  double worst_rot = 0, worst_shift = 0, max_ms = 0;
  int valid = 0, frames = 0;
  int64_t ts = 0;
  for (double th = 20; th < 20 + 120; th += 2.0) {
    const Rigid truth = testrig::tt_pose(th, {0.003 * std::sin(th / 10), 0.002, 0}, {0.2 * std::sin(th / 7), 0, 0});
    const Image16 a = r.img(0, truth, uint64_t(th * 10) + 1), b = r.img(1, truth, uint64_t(th * 10) + 2);
    ts += 33'333'333;
    const auto t0 = std::chrono::steady_clock::now();
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    const CamObs o0 = tr.observe(0, a, pred, acq), o1 = tr.observe(1, b, pred, acq);
    const PoseEstimate e = tr.update(ts, pred, acq, o0, o1);
    max_ms = std::max(max_ms, std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count());
    ++frames;
    if (!e.valid) continue;
    ++valid;
    // the dot labeling is only known up to the 90 deg index symmetry and 5 deg without an index dot, so compare the
    // pose modulo the ring symmetry: the rotation about the axis is compared after removing the 5 deg multiple.
    const Rigid d = truth.inverse() * e.pose;
    const double turn = std::fmod(std::abs(rot_log(d.R)[2]) * 180 / CV_PI + 2.5, 5.0) - 2.5;
    worst_rot = std::max(worst_rot, std::hypot(turn, std::hypot(rot_log(d.R)[0], rot_log(d.R)[1]) * 180 / CV_PI));
    worst_shift = std::max(worst_shift, cv::norm(d.t));
  }
  std::printf("tracker: %d/%d valid, worst rot %.4f deg, worst shift %.3f mm, slowest frame %.1f ms\n", valid, frames, worst_rot, worst_shift, max_ms);
  EXPECT_EQ(valid, frames);
  EXPECT_LT(worst_rot, 0.02);
  EXPECT_LT(worst_shift, 0.15);
}

TEST(Tracker, TurnIsUnwrappedAndMatchesTheRotation) {
  Rig r;
  TurntableTracker tr = r.make();
  int64_t ts = 0;
  double first = 0, last_turn = 0;
  for (double th = 0; th <= 200; th += 2.0) {   // 2 deg a frame: the limit of the tracking is half the 5 deg dot spacing
    const Rigid truth = testrig::tt_pose(th);
    ts += 33'333'333;
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    const PoseEstimate e = tr.update(ts, pred, acq, tr.observe(0, r.img(0, truth), pred, acq), tr.observe(1, r.img(1, truth), pred, acq));
    ASSERT_TRUE(e.valid) << "theta " << th;
    if (th == 2) first = e.turn_deg;   // the turn counts from the first tracked frame (the search frame is the less exact one)
    last_turn = e.turn_deg - first;
  }
  EXPECT_NEAR(last_turn, 198.0, 0.05);   // beyond 180: the unwrapping works
}

TEST(Tracker, LosesLockOnAnEmptyImageAndReacquires) {
  Rig r;
  TurntableTracker tr = r.make();
  const Rigid T = testrig::tt_pose(10);
  const Image16 a = r.img(0, T), b = r.img(1, T), blank(1456, 1088, 62);
  int64_t ts = 0;
  auto step = [&](const Image16& x, const Image16& y) {
    ts += 33'333'333;
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    return tr.update(ts, pred, acq, tr.observe(0, x, pred, acq), tr.observe(1, y, pred, acq));
  };
  EXPECT_TRUE(step(a, b).valid);
  EXPECT_TRUE(step(a, b).valid);
  for (int i = 0; i < 3; ++i) EXPECT_FALSE(step(blank, blank).valid);
  EXPECT_FALSE(tr.locked());
  const PoseEstimate e = step(a, b);
  EXPECT_TRUE(e.valid);
  EXPECT_TRUE(e.acquired);
}

class DimDots : public ::testing::TestWithParam<double> {};
TEST_P(DimDots, StillTrackToAFewHundredthsOfADegree) {
  Rig r;
  TurntableTracker tr = r.make();
  DotRender dim; dim.dot_level = GetParam(); dim.noise = 2.5;   // measured on the rig without a lamp: about 5 counts at 2 ms, 30 at 10 ms
  int64_t ts = 0;
  double worst = 0, track_ms = 0; int tracked = 0;
  for (double th = 0; th < 40; th += 1.5) {
    const Rigid truth = testrig::tt_pose(th);
    dim.seed = uint64_t(th * 10) + 3;
    const Image16 a = testrig::render(r.m, 0, truth, r.table, dim);
    dim.seed += 1;
    const Image16 b = testrig::render(r.m, 1, truth, r.table, dim);
    ts += 33'333'333;
    const bool acq = !tr.locked();
    const auto t0 = std::chrono::steady_clock::now();
    const Rigid pred = tr.predict(ts);
    const CamObs o0 = tr.observe(0, a, pred, acq), o1 = tr.observe(1, b, pred, acq);
    const PoseEstimate e = tr.update(ts, pred, acq, o0, o1);
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    ASSERT_TRUE(e.valid) << "theta " << th;
    if (!acq) { track_ms += ms; ++tracked; }
    const Rigid d = truth.inverse() * e.pose;
    const double turn = std::fmod(std::abs(rot_log(d.R)[2]) * 180 / CV_PI + 2.5, 5.0) - 2.5;
    worst = std::max(worst, std::hypot(turn, std::hypot(rot_log(d.R)[0], rot_log(d.R)[1]) * 180 / CV_PI));
  }
  std::printf("dim dots (%.0f counts): worst rot %.4f deg, tracking frame (both cameras, single thread) %.2f ms\n", GetParam(), worst, track_ms / tracked);
  EXPECT_LT(worst, GetParam() < 10 ? 0.08 : 0.03);
}
INSTANTIATE_TEST_SUITE_P(Contrast, DimDots, ::testing::Values(30.0, 10.0, 5.0));

TEST(Tracker, AcquiresWhenTheRingFitIsOffByTensOfPixels) {
  // Real discs: the calibrated ring was 0.6 mm smaller than the stereo ring fit sees, putting the first pose guess
  // about 10 px off. The acquisition must walk the pose in, not give up on a 6 px gate.
  Rig r;
  TurntableGeometry g; g.ring_radius_mm = 88.4;
  const DotTable bigger = nominal_table(g);
  const Rigid T = testrig::tt_pose(13.0);
  TurntableTracker tr = r.make();   // knows the 87.5 mm ring
  const bool acq = true;
  const Rigid pred;
  const PoseEstimate e = tr.update(1, pred, acq, tr.observe(0, testrig::render(r.m, 0, T, bigger), pred, acq),
                                   tr.observe(1, testrig::render(r.m, 1, T, bigger), pred, acq));
  EXPECT_TRUE(e.valid);
  EXPECT_GE(e.n_used[0] + e.n_used[1], 20);
}

TEST(Tracker, FindsTheSameTableFrameAgainAfterALostLock) {
  // The four index dots are alike, so a search alone cannot tell the table's four quarter turns apart: after a loss it
  // must take the one nearest to where the angle should be, or the rest of the scan lands in a frame turned by 90 deg.
  Rig r;
  TurntableTracker tr = r.make();
  const Image16 blank(1456, 1088, 62);
  int64_t ts = 0;
  double th = 20, first = 0;
  int n = 0, reacq = 0;
  double worst = 0;
  auto step = [&](bool dark) {
    const Rigid truth = testrig::tt_pose(th);
    const Image16 a = dark ? blank : r.img(0, truth, uint64_t(th * 10) + 1), b = dark ? blank : r.img(1, truth, uint64_t(th * 10) + 2);
    ts += 33'333'333;
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    const PoseEstimate e = tr.update(ts, pred, acq, tr.observe(0, a, pred, acq), tr.observe(1, b, pred, acq));
    if (e.valid) {
      if (n == 1) first = e.turn_deg - (th - 20);
      if (n >= 1) worst = std::max(worst, std::abs(e.turn_deg - (th - 20) - first));
      if (e.acquired && n > 1) ++reacq;
      ++n;
    }
  };
  for (th = 20; th < 70; th += 2.0) step(false);   // 2 deg a frame
  for (int k = 0; k < 6; ++k) { th += 2.0; step(true); }   // the dots are gone for six frames, the disc turns on (12 deg)
  for (; th < 140; th += 2.0) step(false);
  std::printf("lost lock: %d re-acquisitions, worst turn error %.3f deg\n", reacq, worst);
  EXPECT_GE(reacq, 1);
  EXPECT_LT(worst, 0.3);
}

TEST(Tracker, ExpectedTurnPicksTheQuarterTurnOfTheLastPose) {
  // A new process (a new pose after the disc was turned by hand) has only the last pose to tell the four alike quarter turns apart.
  Rig r;
  auto acquire = [&](TurntableTracker& tr, double th) {
    const Rigid truth = testrig::tt_pose(th);
    const Rigid pred;
    const bool acq = true;
    return tr.update(1, pred, acq, tr.observe(0, r.img(0, truth, 7), pred, acq), tr.observe(1, r.img(1, truth, 8), pred, acq));
  };
  auto wrap = [](double d) { while (d > 180) d -= 360; while (d <= -180) d += 360; return d; };
  TurntableTracker a = r.make();
  const PoseEstimate e20 = acquire(a, 20);
  ASSERT_TRUE(e20.valid);
  for (double expected_error : {0.0, 40.0, -40.0}) {   // the last pose may be off by less than 45 deg from where the disc is now
    TurntableTracker b = r.make();
    b.expect_turn(e20.axis.theta_deg + 30 + expected_error);
    const PoseEstimate e = acquire(b, 50);
    ASSERT_TRUE(e.valid);
    EXPECT_LT(std::abs(wrap(e.axis.theta_deg - (e20.axis.theta_deg + 30))), 1.0) << expected_error;
  }
}

// How much of the ring the dots of a pose cover: many dots bunched on one side fix the tilt badly.
TEST(DotCoverage, CountsEachDotOnceAndMeasuresTheArcItCovers) {
  const DotTable t = nominal_table({});   // 72 dots, 5 deg apart
  std::vector<DotMeas> m;
  for (int i = 0; i <= 18; ++i) { m.push_back({0, i, 0, 0}); m.push_back({1, i, 0, 0}); }   // both cameras see a quarter
  EXPECT_EQ(dot_coverage(t, m).dots, 19);
  EXPECT_NEAR(dot_coverage(t, m).arc_deg, 90, 1e-6);
  m = {{0, 70, 0, 0}, {0, 71, 0, 0}, {0, 0, 0, 0}, {1, 2, 0, 0}};   // across the 0 deg seam: 350 .. 10 deg
  EXPECT_NEAR(dot_coverage(t, m).arc_deg, 20, 1e-6);
  m.clear();
  EXPECT_EQ(dot_coverage(t, m).dots, 0);
  EXPECT_DOUBLE_EQ(dot_coverage(t, m).arc_deg, 0);
}

TEST(Tracker, APoseSaysHowManyDotsItRestsOnAndTheirArc) {
  Rig r;
  TurntableTracker tr = r.make();
  const Rigid truth = testrig::tt_pose(20);
  const Image16 a = r.img(0, truth, 1), b = r.img(1, truth, 2);
  const Rigid pred = tr.predict(1);
  const PoseEstimate e = tr.update(1, pred, true, tr.observe(0, a, pred, true), tr.observe(1, b, pred, true));
  ASSERT_TRUE(e.valid);
  EXPECT_EQ(e.dots, dot_coverage(r.table, e.kept).dots);
  EXPECT_GE(e.dots, 8);
  EXPECT_DOUBLE_EQ(e.arc_deg, dot_coverage(r.table, e.kept).arc_deg);
  EXPECT_GT(e.arc_deg, 90);
}

TEST(Tracker, AnOffCenterDiscSaysWhichQuarterTurnItIsAt) {
  // The disc sits 2.6 mm off the motor axis: the direction of that offset turns with the disc, so it gives the absolute
  // angle although the four index dots are alike. A fresh search, with nothing known from before, must find it.
  Rig r;
  const cv::Vec3d o(1.5, -2.1, 0);
  for (double th : {10.0, 100.0, 190.0, 280.0}) {
    TurntableTracker tr = r.make();
    // the stored direction is 30 deg wrong: anything under 45 deg must do
    const cv::Vec3d stored = rot_exp({0, 0, 30 * CV_PI / 180}) * o;
    tr.set_center_offset({stored[0], stored[1]});
    const Rigid truth = testrig::tt_pose(th) * Rigid{cv::Matx33d::eye(), o};
    const Rigid pred;
    const PoseEstimate e = tr.update(1, pred, true, tr.observe(0, r.img(0, truth), pred, true), tr.observe(1, r.img(1, truth), pred, true));
    ASSERT_TRUE(e.valid) << th;
    EXPECT_NEAR(std::remainder(e.axis.theta_deg - th, 360.0), 0, 0.1) << th;
  }
}

TEST(Tracker, TheExpectedTurnWinsOverABetterScoringQuarterTurn) {
  // A calibrated table is not exactly the same after a quarter turn, so one quarter turn can score clearly higher than the
  // others (here: three dots placed off the ring make the dots' own numbering fit best). The motor knows where the disc
  // is, the dots do not: the quarter turn nearest the expected angle is taken whatever the scores say.
  Rig r;
  for (int i : {2, 3, 4}) { r.table.dots[size_t(i)].X[0] *= 1.06; r.table.dots[size_t(i)].X[1] *= 1.06; }
  const Rigid truth = testrig::tt_pose(20);
  const Image16 a = r.img(0, truth, 7), b = r.img(1, truth, 8);
  for (double quarter : {90.0, 180.0, -90.0}) {
    TurntableTracker tr = r.make();
    tr.expect_turn(20 + quarter + 8);
    const Rigid pred;
    const PoseEstimate e = tr.update(1, pred, true, tr.observe(0, a, pred, true), tr.observe(1, b, pred, true));
    ASSERT_TRUE(e.valid) << quarter;
    EXPECT_NEAR(std::remainder(e.axis.theta_deg - (20 + quarter), 360.0), 0, 0.5) << quarter;
  }
}

namespace {
// The rig's pictures are made with camera 1 turned by `deg` after its calibration; the tracker knows only the calibration.
PoseEstimate look_turned(const Rig& r, TurntableTracker& tr, const cv::Vec3d& axis, double deg, const Rigid& truth, int64_t ts) {
  const StereoModel real = turn_cam1(r.m, cv::normalize(axis) * (deg * CV_PI / 180));
  DotRender q; q.seed = uint64_t(ts + 3);
  const Image16 a = testrig::render(real, 0, truth, r.table, q), b = testrig::render(real, 1, truth, r.table, q);
  const bool acq = !tr.locked();
  const Rigid pred = tr.predict(ts);
  return tr.update(ts, pred, acq, tr.observe(0, a, pred, acq), tr.observe(1, b, pred, acq));
}
}  // namespace

// 2027-01-01: camera 1 was bumped by 0.1 deg. The dots may say so, but a pose always comes from the cameras as calibrated.
TEST(Tracker, ATurnedCameraIsNamedAndNeverCorrected) {
  Rig r;
  const Rigid truth = testrig::tt_pose(20, {0.003, 0.002, 0}, {0.2, 0, 0});
  int poses = 0, named = 0;
  for (const cv::Vec3d& axis : {cv::Vec3d(1, 0, 0), cv::Vec3d(-1, 0, 0), cv::Vec3d(0, 1, 0), cv::Vec3d(0, 0, 1), cv::Vec3d(-0.6, 0.7, 0.2), cv::Vec3d(0.5, 0.5, 0.7)})
  for (double deg : {0.02, 0.05, 0.1, 0.2, 0.3, 0.4}) {
    SCOPED_TRACE(cv::format("%.2f deg about %.1f %.1f %.1f", deg, axis[0], axis[1], axis[2]));
    TrackParams p; p.name_turned_cameras = true;
    TurntableTracker tr(r.m, r.table, r.axis_from_rig, p);
    const PoseEstimate e = look_turned(r, tr, axis, deg, truth, 1);
    EXPECT_NE(e.valid, tr.cameras_apart());   // a pose, or the reason why there is none
    if (!e.valid) { ++named; continue; }
    ++poses;
    double sum2 = 0;   // the pose fits the dots as seen by the calibrated cameras, as well as it says
    for (const DotMeas& d : e.kept) {   // without the ones it threw out
      cv::Vec2d q;
      ASSERT_TRUE(predict_dot_pixel(r.m, d.cam, r.table.dots[size_t(d.idx)], e.pose, p.solve.rim_samples, q));
      sum2 += cv::norm(cv::Vec2d(d.u, d.v) - q, cv::NORM_L2SQR);
    }
    EXPECT_NEAR(std::sqrt(sum2 / double(e.kept.size())), e.rms_px, 0.1);
    const StationFit f = fit_station(r.m, r.table, e.found, e.pose, p.solve);   // what `pose` reports about the cameras with it
    ASSERT_TRUE(f.ok);
    EXPECT_NEAR(cv::norm(f.cam1_turn) * 180 / CV_PI, deg, 0.02);
  }
  EXPECT_GT(poses, 5);
  EXPECT_GT(named, 5);
}

TEST(Tracker, CamerasTurnedTooFarAreNamedNotTheDots) {
  Rig r;
  TrackParams p; p.name_turned_cameras = true;
  TurntableTracker tr(r.m, r.table, r.axis_from_rig, p);
  EXPECT_FALSE(look_turned(r, tr, {-0.6, 0.7, 0.2}, 0.8, testrig::tt_pose(20), 1).valid);
  EXPECT_TRUE(tr.cameras_apart());
}

TEST(Tracker, WithoutDotsNothingIsSaidAboutTheCameras) {
  Rig r;
  TrackParams p; p.name_turned_cameras = true;
  TurntableTracker tr(r.m, r.table, r.axis_from_rig, p);
  const Image16 dark(1456, 1088);
  EXPECT_FALSE(tr.update(1, Rigid{}, true, tr.observe(0, dark, Rigid{}, true), tr.observe(1, dark, Rigid{}, true)).valid);
  EXPECT_FALSE(tr.cameras_apart());
}
