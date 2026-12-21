#include <gtest/gtest.h>
#include <chrono>
#include "turntable/synthetic_dots.hpp"
#include "turntable/tracker.hpp"
#include "rig_fixture.hpp"
using namespace scanner;

namespace {
struct Rig {
  StereoModel m = testrig::stereo();
  DotTable table = nominal_table({});
  Rigid axis_from_rig = testrig::tt_pose(0).inverse();   // axis frame = the rig's nominal turntable frame
  TurntableTracker make(double smooth_s = 0) const {
    TrackParams p; p.smooth_s = smooth_s;
    return TurntableTracker(m, table, axis_from_rig, p);
  }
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

namespace {
// A disc that stands still, seen with image noise: sd of the turn (deg) and the shift (mm) over the frames, and the valid count.
struct Still { double turn_sd = 0, shift_sd = 0; int valid = 0; };
Still still_noise(double smooth_s, int frames = 60) {
  Rig r;
  TurntableTracker tr = r.make(smooth_s);
  const Rigid truth = testrig::tt_pose(31.3);
  std::vector<double> turn, sz, sx;
  int64_t ts = 0;
  for (int i = 0; i < frames; ++i) {
    DotRender dr; dr.dot_level = 25; dr.noise = 2.5; dr.seed = uint64_t(100 + i);
    ts += 16'666'667;
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    const PoseEstimate e = tr.update(ts, pred, acq, tr.observe(0, testrig::render(r.m, 0, truth, r.table, dr), pred, acq),
                                     tr.observe(1, testrig::render(r.m, 1, truth, r.table, dr), pred, acq));
    if (!e.valid || i < 5) continue;   // the first frames: the search, the restart of the turn counter
    turn.push_back(e.turn_deg); sz.push_back(e.axis.shift_mm[2]); sx.push_back(e.axis.shift_mm[0]);
  }
  auto sd = [](const std::vector<double>& v) {
    double m = 0, q = 0;
    for (double x : v) m += x;
    m /= double(v.size());
    for (double x : v) q += (x - m) * (x - m);
    return std::sqrt(q / double(v.size()));
  };
  Still s;
  s.valid = int(turn.size());
  s.turn_sd = sd(turn);
  s.shift_sd = std::max(sd(sz), sd(sx));
  return s;
}
}  // namespace

TEST(Tracker, SmoothingTiltAndShiftCutsTheNoiseOfAStillDisc) {
  const Still free = still_noise(0), smooth = still_noise(0.4);
  std::printf("still disc: free turn sd %.4f deg shift sd %.4f mm; smoothed turn sd %.4f deg shift sd %.4f mm\n", free.turn_sd, free.shift_sd, smooth.turn_sd, smooth.shift_sd);
  EXPECT_GT(smooth.valid, 40);
  EXPECT_LT(smooth.shift_sd, 0.6 * free.shift_sd);
  EXPECT_LE(smooth.turn_sd, free.turn_sd * 1.05);
}

TEST(Tracker, SmoothedTrackerStillFollowsTheTurn) {
  Rig r;
  TurntableTracker tr = r.make(0.4);
  int64_t ts = 0;
  double first = 0, last_turn = 0;
  for (double th = 0; th <= 200; th += 2.0) {
    const Rigid truth = testrig::tt_pose(th);
    ts += 16'666'667;
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    const PoseEstimate e = tr.update(ts, pred, acq, tr.observe(0, r.img(0, truth), pred, acq), tr.observe(1, r.img(1, truth), pred, acq));
    ASSERT_TRUE(e.valid) << "theta " << th;
    if (th == 2) first = e.turn_deg;
    last_turn = e.turn_deg - first;
    if (th > 20) {   // the pose is the true one, not a lagging one
      const Rigid d = truth.inverse() * e.pose;
      EXPECT_LT(cv::norm(d.t), 0.1) << "theta " << th;
    }
  }
  EXPECT_NEAR(last_turn, 198.0, 0.05);
}

TEST(Tracker, ARealTiltOrShiftJumpIsFollowedNotSmoothedAway) {
  Rig r;
  TurntableTracker tr = r.make(0.4);
  int64_t ts = 0;
  Rigid truth = testrig::tt_pose(20);
  double err_after = 1e9;
  for (int i = 0; i < 40; ++i) {
    if (i == 20) truth = Rigid{truth.R, truth.t + cv::Vec3d(0, 0, 1.5)};   // the disc is lifted 1.5 mm
    ts += 16'666'667;
    const bool acq = !tr.locked();
    const Rigid pred = tr.predict(ts);
    const PoseEstimate e = tr.update(ts, pred, acq, tr.observe(0, r.img(0, truth), pred, acq), tr.observe(1, r.img(1, truth), pred, acq));
    ASSERT_TRUE(e.valid) << i;
    if (i == 22) err_after = cv::norm((truth.inverse() * e.pose).t);
  }
  EXPECT_LT(err_after, 0.3);
}
