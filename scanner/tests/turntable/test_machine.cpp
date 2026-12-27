#include <gtest/gtest.h>
#include <cmath>
#include "turntable/machine.hpp"
#include "turntable/rig_fixture.hpp"
using namespace scanner;

namespace {
Machine tilting_machine() {
  return Machine{testrig::tt_pose(0), Rigid{rot_exp({0.003, 0, 0}), {0.5, 0, 0}},
                 TiltAxis{{0, 40, 250}, cv::normalize(cv::Vec3d(1, 0.02, 0)), 1, 0}};
}
// The pixels of every dot both cameras can see at pose T.
std::vector<DotMeas> dots_at(const StereoModel& s, const DotTable& table, const Rigid& T) {
  std::vector<DotMeas> out;
  for (int cam = 0; cam < 2; ++cam)
    for (int i = 0; i < int(table.dots.size()); ++i) {
      cv::Vec2d px;
      if (dot_faces_camera(s, cam, table.dots[size_t(i)], T, 0.3) && predict_dot_pixel(s, cam, table.dots[size_t(i)], T, 8, px))
        out.push_back({cam, i, px[0], px[1]});
    }
  return out;
}
}  // namespace

TEST(Machine, FindsHowTheDiscSitsOnTheAxis) {
  const Rigid axis = testrig::tt_pose(0), M{rot_exp({0.003, -0.002, 0}), {0.8, -0.3, 0.1}};
  std::vector<Rigid> poses;
  for (int k = 0; k < 36; ++k) poses.push_back(axis * Rigid{rot_exp({0, 0, k * CV_PI / 18}), {0, 0, 0}} * M);
  const Rigid got = disc_on_axis(axis.inverse(), poses);
  EXPECT_LT(cv::norm(got.t - M.t), 1e-6);
  EXPECT_LT(cv::norm(rot_log(got.R.t() * M.R)), 1e-6);
}

TEST(Machine, DotsGiveTurnAndTilt) {
  const StereoModel s = testrig::stereo();
  const DotTable table = nominal_table(TurntableGeometry{});
  const Machine m = tilting_machine();
  const auto meas = dots_at(s, table, machine_pose(m, 31.2, 9.6));
  const MachineSolution got = solve_machine(s, table, meas, m, 30, 10, SolveParams{});
  ASSERT_TRUE(got.ok);
  EXPECT_NEAR(got.theta_deg, 31.2, 0.001);
  EXPECT_NEAR(got.alpha_deg, 9.6, 0.001);
}

TEST(Machine, WithoutATiltAxisOnlyTheTurnIsSolved) {
  const StereoModel s = testrig::stereo();
  const DotTable table = nominal_table(TurntableGeometry{});
  Machine m = tilting_machine();
  m.tilt.reset();
  const MachineSolution got = solve_machine(s, table, dots_at(s, table, machine_pose(m, -44, 0)), m, -43, 0, SolveParams{});
  ASSERT_TRUE(got.ok);
  EXPECT_NEAR(got.theta_deg, -44, 0.001);
  EXPECT_EQ(got.alpha_deg, 0);
}

TEST(Machine, FindsTheTiltAxis) {
  Machine m = tilting_machine();
  m.disc_on_axis = Rigid{};
  const DotTable table = nominal_table(TurntableGeometry{});
  std::vector<TiltSample> s;
  for (double a : {-16.0, -8.0, 8.0, 16.0}) s.push_back({a, machine_pose(m, 0, 0), machine_pose(m, 0, a * 0.97)});
  const auto t = fit_tilt_axis(s);
  ASSERT_TRUE(t.has_value());
  EXPECT_LT(cv::norm(t->u - m.tilt->u), 1e-6);
  EXPECT_LT(cv::norm((m.tilt->p - t->p).cross(m.tilt->u)), 1e-4);   // the same line
  EXPECT_NEAR(t->scale, 0.97, 1e-6);
  EXPECT_LT(tilt_fit_error(table, *t, s), 1e-4);
  s[0].tilted.t += cv::Vec3d(0, 0.5, 0);   // one sample that does not fit one rigid axis
  EXPECT_GT(tilt_fit_error(table, *t, s), 0.4);
}

TEST(Machine, NoTiltAxisFromTooFewAngles) {
  const Rigid T = testrig::tt_pose(0);
  EXPECT_FALSE(fit_tilt_axis({{8, T, T}, {-8, T, T}}).has_value());
}

TEST(MachineCheck, IsSilentWhenTheDiscSitsAsCalibratedAndSaysWhenItLeans) {
  const StereoModel s = testrig::stereo();
  const DotTable table = nominal_table(TurntableGeometry{});
  const Machine m = tilting_machine();
  const Rigid truth = machine_pose(m, 60, -10);
  EXPECT_EQ(machine_check(s, table, dots_at(s, table, truth), m, 60.4, -9.6, truth, SolveParams{}), "");
  // the disc leans 0.8 deg to a side the arm cannot tip it
  const Rigid leaning = truth * Rigid{rot_exp({0, 0.8 * CV_PI / 180, 0}), {0, 0, 0}};
  EXPECT_NE(machine_check(s, table, dots_at(s, table, leaning), m, 60, -10, leaning, SolveParams{}).find("leans"), std::string::npos);
  const Rigid moved{truth.R, truth.t + cv::Vec3d(5, 0, 0)};   // too far for the calibrated axes to fit at all
  EXPECT_NE(machine_check(s, table, dots_at(s, table, moved), m, 60, -10, moved, SolveParams{}).find("leans"), std::string::npos);
}

TEST(Machine, RefusesATiltAxisFromAnArmThatDidNotMoveAsAsked) {
  EXPECT_TRUE(tilt_axis_usable(TiltAxis{{}, {1, 0, 0}, 0.97, 0.08}));
  EXPECT_FALSE(tilt_axis_usable(TiltAxis{{}, {1, 0, 0}, 0.02, 0.08}));   // the arm stood still
  EXPECT_FALSE(tilt_axis_usable(TiltAxis{{}, {1, 0, 0}, 1.5, 0.08}));    // wrong gear ratio
  EXPECT_FALSE(tilt_axis_usable(TiltAxis{{}, {1, 0, 0}, 1.0, 2.0}));     // not one rigid axis
}

TEST(Machine, CalibratesTiltsOnlyWhereTheScanGoes) {
  EXPECT_TRUE(tilt_calib_angles({}).empty());
  EXPECT_EQ(tilt_calib_angles({10, 16, -10, -16}), (std::vector<double>{-16, -8, 8, 16}));
  EXPECT_EQ(tilt_calib_angles({10, 20}), (std::vector<double>{5, 10, 15, 20}));    // never to the other side
  EXPECT_EQ(tilt_calib_angles({-12}), (std::vector<double>{-3, -6, -9, -12}));
}
