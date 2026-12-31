#include <gtest/gtest.h>
#include <algorithm>
#include <cmath>
#include <vector>
#include "turntable/pose_measure.hpp"
#include "turntable/rigid.hpp"
#include "turntable/tilt_home.hpp"
using namespace scanner;

namespace {
// An arm behind a gear with play: the arm follows the motor only once the play is taken up. The dots see the disc
// tilted by the arm's angle along an unknown direction (plus a part across it).
struct Arm {
  double at, sign = 1, across = 0;
  double play = 2;       // degrees of play in the gear (a plastic one: 1 deg alone does not move the arm)
  double visible = 90;   // dots are seen up to this tilt
  double motor = at;     // the arm rests in the middle of the play
  std::vector<double> moves = {};
  TiltHomeResult home(double counted) {
    return home_tilt(
        [this]() -> std::optional<cv::Vec2d> {
          if (std::abs(at) > visible) return std::nullopt;
          const cv::Vec2d u(0.6, 0.8), v(-0.8, 0.6);
          return u * (sign * at) + v * across;
        },
        [this](double d) {
          moves.push_back(d);
          motor += d;
          at = std::clamp(at, motor - play / 2, motor + play / 2);
        },
        counted);
  }
};
}

TEST(TiltHome, ReturnsToLevelWhicheverWayTheMotorTurnsTheArm) {
  for (double sign : {1.0, -1.0})
    for (double counted : {30.0, 0.0}) {   // the count may be right or lost
      Arm a{30, sign};
      const TiltHomeResult r = a.home(counted);
      EXPECT_EQ(r.end, TiltHomeResult::End::Level) << sign << " " << counted;
      EXPECT_NEAR(a.at, 0, 0.1) << sign << " " << counted;
    }
}
TEST(TiltHome, SmallErrorsAreCorrectedThroughThePlayOfTheGear) {
  for (double start : {0.6, -0.6}) {
    Arm a{start};
    EXPECT_EQ(a.home(0).end, TiltHomeResult::End::Level) << start;
    EXPECT_NEAR(a.at, 0, 0.1) << start;
    ASSERT_GE(a.moves.size(), 3u);
    EXPECT_EQ(a.moves.back(), 3) << start;   // every correction ends with the same approach, larger than the play
  }
}
// The arm was moved by hand: the count says 80, the dots say 1. The dots are believed, not the count.
TEST(TiltHome, DoesNotDriveByACountTheDotsContradict) {
  Arm a{1};
  EXPECT_EQ(a.home(80).end, TiltHomeResult::End::Level);
  EXPECT_NEAR(a.at, 0, 0.1);
  for (double d : a.moves) EXPECT_LT(std::abs(d), 15) << d;
}
TEST(TiltHome, DoesNotMoveALevelArm) {
  Arm a{0.05};
  EXPECT_EQ(a.home(0).end, TiltHomeResult::End::Level);
  EXPECT_TRUE(a.moves.empty());
}
TEST(TiltHome, UsesTheCountedStepsWhenTheDotsAreOutOfView) {
  Arm a{40};
  a.visible = 20;
  EXPECT_EQ(a.home(39).end, TiltHomeResult::End::Level);
  EXPECT_NEAR(a.at, 0, 0.1);
}
TEST(TiltHome, SaysSoWhenTheDotsStayOutOfView) {
  Arm a{40};
  a.visible = 20;
  EXPECT_EQ(a.home(0).end, TiltHomeResult::End::NoDots);
  EXPECT_TRUE(a.moves.empty());
}
TEST(TiltHome, GivesUpWhenTheArmDoesNotFollow) {
  int moves = 0;
  const TiltHomeResult r = home_tilt([] { return std::optional<cv::Vec2d>(cv::Vec2d(3, 0)); }, [&](double) { ++moves; }, 0);
  EXPECT_EQ(r.end, TiltHomeResult::End::NoResponse);
  EXPECT_EQ(moves, 1);
}
TEST(TiltHome, LeavesWhatTheTiltAxisCannotRemove) {
  Arm a{5, 1, 0.4};
  const TiltHomeResult r = a.home(5);
  EXPECT_EQ(r.end, TiltHomeResult::End::Offset);
  EXPECT_NEAR(r.left_deg, 0.4, 0.05);
  EXPECT_NEAR(a.at, 0, 0.1);
}

// The scan measures station 1 only; the other stations are that pose turned about the calibrated axis.
TEST(TurnedPose, TurnsThePoseAboutTheAxis) {
  const Rigid axis_from_rig{rot_exp({0.3, -0.2, 0.1}), {10, -20, 300}};
  const Rigid first = axis_from_rig.inverse() * Rigid{rot_exp({0.02, -0.01, 0}) * rot_exp({0, 0, 1.0}), {1.5, -0.5, 2}};
  const AxisPose a = axis_pose(axis_from_rig, first), b = axis_pose(axis_from_rig, turned_pose(axis_from_rig, first, -90));
  EXPECT_NEAR(b.theta_deg, a.theta_deg - 90, 1e-9);
  EXPECT_NEAR(b.tilt_deg, a.tilt_deg, 1e-9);
  EXPECT_NEAR(b.shift_mm[0], a.shift_mm[1], 1e-9);    // x, y turn with the disc ...
  EXPECT_NEAR(b.shift_mm[1], -a.shift_mm[0], 1e-9);
  EXPECT_NEAR(b.shift_mm[2], a.shift_mm[2], 1e-9);    // ... the height stays
}

// The tilted turn needs no tilt-axis calibration: the pose before and after the tilt (turntable unmoved) give the axis.
TEST(TiltedAxis, TurningAboutItMatchesTheRealTurntable) {
  const Rigid axis_from_rig{rot_exp({0.3, -0.2, 0.1}), {10, -20, 300}};
  const Rigid first = axis_from_rig.inverse() * Rigid{rot_exp({0.01, 0, 0}) * rot_exp({0, 0, 1.0}), {0.5, -0.3, 0}};
  // the whole turntable tilted 30 deg about a line 145 mm from its axis
  const cv::Vec3d on_line(145, 0, -40);
  const Rigid about{rot_exp({0, 30 * CV_PI / 180, 0}), {0, 0, 0}};
  const Rigid tilt_in_axis{about.R, on_line - about.R * on_line};
  const Rigid D = axis_from_rig.inverse() * tilt_in_axis * axis_from_rig;
  const Rigid tilted = D * first;
  const Rigid got = turned_pose(tilted_axis(axis_from_rig, first, tilted), tilted, -60);
  const Rigid real = D * turned_pose(axis_from_rig, first, -60);   // turn the disc, then tilt it all
  EXPECT_LT(pose_move(real, got).deg, 1e-6);
  EXPECT_LT(pose_move(real, got).mm, 1e-6);
  EXPECT_NEAR(tilt_between(first, tilted), 30, 1e-9);
}

namespace {
// An arm that turns `scale` times what is asked, up to a stop, and is seen up to `seen_to`.
struct GoArm {
  double at = 0, counted = 0, scale = 1, stop_at = 90, seen_to = 90;
  int moves = 0;
  TiltReach reach(double target) {
    return reach_tilt(target, counted, [&](double t) { ++moves; at = std::min(at + (t - counted) * scale, stop_at); counted = t; },
                      [&]() -> std::optional<double> { return std::abs(at) > seen_to ? std::nullopt : std::optional<double>(at); },
                      [&](double a) { counted = a; });
  }
};
}  // namespace
using ReachEnd = TiltReach::End;

TEST(ReachTilt, OneMoveWhenTheArmGoesWhereItIsAsked) {
  GoArm a;
  const TiltReach r = a.reach(20);
  EXPECT_EQ(r.end, ReachEnd::There);
  EXPECT_NEAR(r.angle_deg, 20, 1e-9);
  EXPECT_EQ(a.moves, 1);
}
TEST(ReachTilt, CorrectsAnArmThatIsOff) {
  GoArm a;
  a.scale = 0.8;
  const TiltReach r = a.reach(-30);
  EXPECT_EQ(r.end, ReachEnd::There);
  EXPECT_NEAR(a.at, -30, 1);
  EXPECT_NEAR(a.counted, a.at, 1e-9);   // the count now says what the dots saw
}
TEST(ReachTilt, StopsPushingAnArmThatIsBlockedOrGoesTheWrongWay) {
  GoArm a;
  a.stop_at = 4;
  EXPECT_EQ(a.reach(20).end, ReachEnd::Blocked);
  EXPECT_EQ(a.moves, 1);
  GoArm late;
  late.stop_at = 15;   // gets most of the way, then no further
  EXPECT_EQ(late.reach(20).end, ReachEnd::Blocked);
  EXPECT_EQ(late.moves, 2);
  GoArm wrong;
  wrong.scale = -1;
  EXPECT_EQ(wrong.reach(20).end, ReachEnd::Blocked);
  EXPECT_EQ(wrong.moves, 1);
}
TEST(ReachTilt, TakesWhatItGetsAfterTwoCorrections) {
  GoArm a;
  a.scale = 0.6;
  const TiltReach r = a.reach(30);
  EXPECT_EQ(r.end, ReachEnd::Near);
  EXPECT_NEAR(r.angle_deg, a.at, 1e-9);
  EXPECT_EQ(a.moves, 3);
}
TEST(ReachTilt, SaysWhenTheDotsAreOutOfView) {
  GoArm a;
  a.seen_to = 25;
  EXPECT_EQ(a.reach(30).end, ReachEnd::NoDots);
}

// A scan needs the angle known, not exact: about there is good enough, but near the end of the safe range it is 1 deg.
TEST(ReachTilt, AScanTakesAnAngleThatIsAboutRight) {
  EXPECT_DOUBLE_EQ(scan_tilt_tolerance(15, -30, 30), 3.75);
  EXPECT_DOUBLE_EQ(scan_tilt_tolerance(-20, -30, 30), 5);
  EXPECT_DOUBLE_EQ(scan_tilt_tolerance(5, -30, 30), 1.25);
  EXPECT_DOUBLE_EQ(scan_tilt_tolerance(28, -30, 30), 2);
  EXPECT_DOUBLE_EQ(scan_tilt_tolerance(-30, -30, 30), 1);
}
