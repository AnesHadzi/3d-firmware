#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <opencv2/imgproc.hpp>
#include "calib/calibrate.hpp"
#include "calib/synthetic.hpp"
#include "calib_test_rig.hpp"
#include "common/errors.hpp"
using namespace scanner;
using namespace scanner::calibtest;

namespace {
// 25 board poses (tilts +-40 deg about the horizontal axis, yaw +-20 deg about the vertical axis, spread over the
// view) rendered for both cameras with noise sigma 1, plus one pair whose cam1 image shows a different pose.
struct Views {
  Rig rig = make_rig(true);
  BoardConfig board;
  std::vector<CalibInput> good;
  CalibInput corrupted;
  double render_s = 0;
};
const Views& views() {
  static const Views v = [] {
    Views s;
    const auto t0 = std::chrono::steady_clock::now();
    const double tilts[5] = {-40, -20, 0, 20, 40}, yaws[5] = {-20, -10, 0, 10, 20};
    auto render_pair = [&](const BoardPose& p0, const BoardPose& p1, const std::string& name, int k) {
      cv::Vec3d r, t;
      CalibInput in;
      in.name = name;
      board_in_cam(p0, s.rig.w0, r, t);
      in.img0 = render_charuco(s.board, s.rig.model.cam0, r, t, 1.0, 100 + k);
      board_in_cam(p1, s.rig.w1, r, t);
      in.img1 = render_charuco(s.board, s.rig.model.cam1, r, t, 1.0, 200 + k);
      return in;
    };
    for (int k = 0; k < 25; ++k) {
      const cv::Vec3d c(35 * std::sin(1.7 * k), 45 * std::cos(1.1 * k), 30 + 35 * std::sin(0.9 * k + 0.5));
      const BoardPose p = board_pose(s.board, c, tilts[k % 5], yaws[(k / 5 + k) % 5]);
      s.good.push_back(render_pair(p, p, "view" + std::to_string(k), k));
    }
    const BoardPose a = board_pose(s.board, {0, 0, 40}, 10, 5);
    const BoardPose b = board_pose(s.board, {20, -25, 50}, -15, -10);   // what cam1 "sees" instead
    s.corrupted = render_pair(a, b, "corrupted", 99);
    s.render_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
    return s;
  }();
  return v;
}
double angle_deg(const cv::Matx33d& R) {
  const cv::Vec3d z = R.t() * cv::Vec3d(0, 0, 1);
  return std::acos(std::clamp(z[2], -1.0, 1.0)) * 180.0 / CV_PI;
}
}  // namespace

TEST(Calibrate, RecoversSyntheticRig) {
  const Views& v = views();
  const auto t0 = std::chrono::steady_clock::now();
  const CalibResult r = calibrate_stereo(v.good, v.board, CalibLimits{});
  const double calib_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  std::printf("%s", format_report(r).c_str());
  std::printf("render %.2f s (51 images), calibrate %.2f s\n", v.render_s, calib_s);
  const StereoModel& t = v.rig.model;
  const double true_base = cv::norm(t.T), true_angle = angle_deg(t.R);
  for (int ci = 0; ci < 2; ++ci) {
    const CameraModel& c = ci == 0 ? r.model.cam0 : r.model.cam1;
    const CameraModel& tc = ci == 0 ? t.cam0 : t.cam1;
    std::printf("cam%d: fx %.3f (true %.3f, %.3f%%)  fy %.3f  cx %.3f (true %.1f)  cy %.3f (true %.1f)  k1 %.5f (true %.3f)"
                "  k2 %.5f p1 %.6f p2 %.6f k3 %.5f  rms %.4f\n",
                ci, c.K(0, 0), tc.K(0, 0), 100 * (c.K(0, 0) / tc.K(0, 0) - 1), c.K(1, 1), c.K(0, 2), tc.K(0, 2),
                c.K(1, 2), tc.K(1, 2), c.dist[0], tc.dist[0], c.dist[1], c.dist[2], c.dist[3], c.dist[4],
                ci == 0 ? r.rms0 : r.rms1);
    EXPECT_NEAR(c.K(0, 0), tc.K(0, 0), 0.005 * tc.K(0, 0));
    EXPECT_NEAR(c.K(1, 1), tc.K(1, 1), 0.005 * tc.K(1, 1));
    EXPECT_NEAR(c.K(0, 2), tc.K(0, 2), 2.0);
    EXPECT_NEAR(c.K(1, 2), tc.K(1, 2), 2.0);
    EXPECT_NEAR(c.dist[0], tc.dist[0], 0.02);
    EXPECT_EQ(c.size, tc.size);
  }
  std::printf("baseline %.3f mm (true %.3f), axis angle %.3f deg (true %.3f), T (%.2f %.2f %.2f) true (%.2f %.2f %.2f)\n",
              r.baseline_mm, true_base, r.axis_angle_deg, true_angle, r.model.T[0], r.model.T[1], r.model.T[2],
              t.T[0], t.T[1], t.T[2]);
  std::printf("rms cam0 %.4f cam1 %.4f stereo %.4f px, coverage %.2f %.2f\n", r.rms0, r.rms1, r.rms_stereo,
              r.coverage0, r.coverage1);
  EXPECT_NEAR(r.baseline_mm, true_base, 0.5);
  EXPECT_NEAR(r.axis_angle_deg, true_angle, 0.3);
  EXPECT_NEAR(true_angle, 60.0, 1e-9);
  EXPECT_LT(r.rms0, 0.3);
  EXPECT_LT(r.rms1, 0.3);
  EXPECT_LT(r.rms_stereo, 0.3);
  EXPECT_LT(cv::norm(r.model.T - t.T), 1.0);
  ASSERT_EQ(r.views.size(), 25u);
  int pairs = 0;
  for (const auto& vr : r.views) pairs += vr.used_pair;
  EXPECT_GE(pairs, 24);
  for (const auto& w : r.warnings) EXPECT_EQ(w.find("RMS"), std::string::npos) << w;
}

TEST(Calibrate, TooFewViewsThrowsWithPartialResult) {
  const Views& v = views();
  const std::vector<CalibInput> five(v.good.begin(), v.good.begin() + 5);
  CalibResult partial;
  try {
    calibrate_stereo(five, v.board, CalibLimits{}, &partial);
    FAIL() << "expected CalibError";
  } catch (const CalibError& e) {
    const std::string msg = e.what();
    EXPECT_NE(msg.find("cam0 5"), std::string::npos) << msg;
    EXPECT_NE(msg.find("10"), std::string::npos) << msg;
  }
  EXPECT_EQ(partial.views.size(), 5u);
  EXPECT_GT(partial.views[0].corners0, 12);
  EXPECT_FALSE(format_report(partial).empty());
  // Without the out-parameter the error is still thrown.
  EXPECT_THROW(calibrate_stereo(five, v.board, CalibLimits{}), CalibError);
}

TEST(Calibrate, CorruptedPairDroppedAsOutlier) {
  const Views& v = views();
  std::vector<CalibInput> in = v.good;
  in.insert(in.begin() + 12, v.corrupted);
  const CalibResult r = calibrate_stereo(in, v.board, CalibLimits{});
  ASSERT_EQ(r.views.size(), 26u);
  const ViewReport& bad = r.views[12];
  EXPECT_EQ(bad.name, "corrupted");
  EXPECT_FALSE(bad.used_pair);
  EXPECT_NE(bad.note.find("outlier"), std::string::npos) << bad.note;
  EXPECT_GT(bad.err_stereo, 1.0);
  for (size_t i = 0; i < r.views.size(); ++i) {
    if (i == 12) continue;
    EXPECT_EQ(r.views[i].note.find("pair outlier"), std::string::npos) << r.views[i].name << ": " << r.views[i].note;
  }
  EXPECT_NEAR(r.baseline_mm, cv::norm(v.rig.model.T), 0.5);
  EXPECT_LT(r.rms_stereo, 0.3);
}

// Non-projective warp (sinusoidal, 4 px amplitude): no camera pose explains it, so the view's error is a few px.
static cv::Mat warp(const cv::Mat& img) {
  cv::Mat mx(img.size(), CV_32F), my(img.size(), CV_32F);
  for (int y = 0; y < img.rows; ++y)
    for (int x = 0; x < img.cols; ++x) {
      mx.at<float>(y, x) = float(x + 4.0 * std::sin(2 * CV_PI * y / 250.0));
      my.at<float>(y, x) = float(y + 4.0 * std::sin(2 * CV_PI * x / 250.0));
    }
  cv::Mat out;
  cv::remap(img, out, mx, my, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  return out;
}

TEST(Calibrate, OutlierFloorKeepsGoodViewDropsBadView) {
  const Views& v = views();
  std::vector<CalibInput> in = v.good;
  in[5].img0 = warp(in[5].img0);
  const CalibResult r = calibrate_stereo(in, v.board, CalibLimits{});
  std::printf("%s", format_report(r).c_str());
  // The warped view: a few px of error, above max(3 x median, 0.3 px) -> dropped.
  EXPECT_FALSE(r.views[5].used0);
  EXPECT_GT(r.views[5].err0, 1.0);
  EXPECT_NE(r.views[5].note.find("cam0 outlier"), std::string::npos) << r.views[5].note;
  // cam1: the median is ~0.06 px; the worst view (~0.2 px) exceeds 3 x median but not the 0.3 px floor -> kept.
  std::vector<double> e1;
  for (const auto& vr : r.views) if (vr.used1) e1.push_back(vr.err1);
  ASSERT_EQ(e1.size(), 25u);
  std::sort(e1.begin(), e1.end());
  const double med = e1[e1.size() / 2], worst = e1.back();
  std::printf("cam1 median %.3f px, worst kept %.3f px\n", med, worst);
  EXPECT_LT(med, 0.1);
  EXPECT_GT(worst, 3.0 * med);   // would have been dropped without the floor
  EXPECT_LT(worst, 0.3);
  for (const auto& vr : r.views) EXPECT_TRUE(vr.used1) << vr.name << ": " << vr.note;
}
