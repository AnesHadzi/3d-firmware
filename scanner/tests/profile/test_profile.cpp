#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include "../support/synthetic_rig.hpp"
#include "profile/profile.hpp"
using namespace scanner;
using scanner::test::make_rig;
using scanner::test::peaks_from_points;
using scanner::test::plane_points;

namespace {
ProfileConfig cfg() {
  ProfileConfig c;
  c.line_axis = LineAxis::Rows;
  return c;
}
cv::Vec3d v3(const ProfilePoint& p) { return {p.X[0], p.X[1], p.X[2]}; }
// Distance from p to the nearest truth point.
double nearest(const std::vector<cv::Vec3d>& truth, const cv::Vec3d& p) {
  double best = 1e30;
  for (const auto& t : truth) best = std::min(best, cv::norm(t - p));
  return best;
}
// float storage limits accuracy to ~1.5e-5 mm at 240 mm; compare in double via the nearest truth point
// with a float-aware tolerance, and check the double pipeline separately where needed.
constexpr double kFloatTol = 6e-5;
void void_peaks(Peaks& p, size_t i) {
  p.reason[i] = Reason::NoLaser; p.pos[i] = NAN; p.fwhm[i] = NAN; p.value[i] = 0; p.width[i] = 0;
}
std::string slurp(const std::filesystem::path& f) {
  std::ifstream in(f);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}
}  // namespace

TEST(Profile, SyntheticRigRowsMatchInBothCameras) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  ASSERT_EQ(X.size(), 200u);
  for (const auto& x : X) {
    EXPECT_NEAR(signed_distance(rig.plane, x), 0.0, 1e-9);
    const double v0 = project_cam0(rig.model, x).y, v1 = project_cam1(rig.model, x).y;
    EXPECT_NEAR(v0, std::round(v0), 1e-9);
    EXPECT_NEAR(v1, v0, 1e-9);
  }
  EXPECT_LT(cv::norm(rig.aim_point - cv::Vec3d(0, 0, 239)), 1e-9);
  EXPECT_NEAR(signed_distance(rig.plane, rig.aim_point), 0.0, 1e-9);
}

TEST(Profile, TwoCameraPointsExactWithPlane) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto r = build_profile(rig.model, rig.plane, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 200);
  EXPECT_EQ(r.stats.one_cam0, 0);
  EXPECT_EQ(r.stats.one_cam1, 0);
  EXPECT_EQ(r.stats.unmatched, 0);
  EXPECT_EQ(r.stats.rejected_plane, 0);
  ASSERT_EQ(r.points.size(), 200u);
  // Points come out in cam0 line order = the order of X (rows ascending).
  for (size_t i = 0; i < X.size(); ++i) {
    EXPECT_LT(cv::norm(v3(r.points[i]) - X[i]), kFloatTol) << i;
    EXPECT_EQ(r.points[i].source, 2);
    EXPECT_FLOAT_EQ(r.points[i].weight, 1.0f / 9.0f);
  }
  EXPECT_NEAR(r.stats.plane_drift_mm, 0.0, 1e-6);
  EXPECT_LT(r.stats.gap_mean_mm, 1e-6);
  EXPECT_EQ(r.stats.reasons_cam0[0], 200);
  EXPECT_EQ(r.stats.reasons_cam0[1], 1088 - 200);
  EXPECT_EQ(r.stats.reasons_cam1[0], 200);
}

TEST(Profile, TwoCameraPointsExactInDouble) {
  // The PLY point is float; check the double-precision geometry by triangulating the same peaks directly.
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  double max_err = 0;
  for (size_t i = 0; i < p0.size(); ++i) {
    if (p0.reason[i] != Reason::Ok) continue;
    const auto d0 = pixel_dirs(rig.model.cam0, {{p0.pos[i], double(i)}});
    const auto d1 = pixel_dirs(rig.model.cam1, {{p1.pos[i], double(i)}});
    const auto t = triangulate_midpoint(cam0_ray(d0[0]), cam1_ray(rig.model, d1[0]));
    ASSERT_TRUE(t);
    max_err = std::max(max_err, nearest(X, t->X));
  }
  EXPECT_LT(max_err, 1e-6);
}

TEST(Profile, MissingCam1PeaksGiveOneCameraPoints) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  int removed = 0, seen = 0;
  for (size_t i = 0; i < p1.size(); ++i)
    if (p1.reason[i] == Reason::Ok && (seen++ % 2 == 0)) { void_peaks(p1, i); ++removed; }
  ASSERT_EQ(removed, 100);
  const auto r = build_profile(rig.model, rig.plane, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 100);
  EXPECT_EQ(r.stats.one_cam0, 100);
  EXPECT_EQ(r.stats.one_cam1, 0);
  EXPECT_EQ(r.stats.unmatched, 100);
  ASSERT_EQ(r.points.size(), 200u);
  for (const auto& p : r.points) {
    EXPECT_LT(nearest(X, v3(p)), kFloatTol);
    EXPECT_NEAR(signed_distance(rig.plane, v3(p)), 0.0, kFloatTol);
    if (p.source != 2) {
      EXPECT_EQ(p.source, 0);   // cam1 missing: the point was seen by cam0 only
      EXPECT_FLOAT_EQ(p.weight, float(1.0 / 9.0 / 1.96));
    }
    else EXPECT_FLOAT_EQ(p.weight, float(1.0 / 9.0));
  }
}

TEST(Profile, UnusedCam1PeaksGiveOneCameraPoints) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  const auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  int removed = 0, seen = 0;
  for (size_t i = 0; i < p0.size(); ++i)
    if (p0.reason[i] == Reason::Ok && (seen++ % 4 == 0)) { void_peaks(p0, i); ++removed; }
  const auto r = build_profile(rig.model, rig.plane, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 200 - removed);
  EXPECT_EQ(r.stats.one_cam1, removed);
  EXPECT_EQ(r.stats.one_cam0, 0);
  for (const auto& p : r.points) {
    EXPECT_LT(nearest(X, v3(p)), kFloatTol);
    if (p.source != 2) { EXPECT_EQ(p.source, 1); }   // cam0 missing: seen by cam1 only
  }
}

TEST(Profile, EpipolarMatchingWithoutPlane) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto r = build_profile(rig.model, std::nullopt, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 200);
  EXPECT_EQ(r.stats.one_cam0 + r.stats.one_cam1, 0);
  EXPECT_EQ(r.stats.unmatched, 0);
  EXPECT_EQ(r.stats.plane_drift_mm, 0.0);
  ASSERT_EQ(r.points.size(), 200u);
  for (size_t i = 0; i < X.size(); ++i) {
    EXPECT_LT(cv::norm(v3(r.points[i]) - X[i]), kFloatTol) << i;
    EXPECT_EQ(r.points[i].source, 2);
  }
}

TEST(Profile, EpipolarMatchingDenseLine) {
  // A peak on every row (as on real frames): several cam1 peaks lie within the radius of each epipolar line.
  const auto rig = make_rig();
  const auto X = plane_points(rig, 2000, 20);
  ASSERT_GT(X.size(), 150u);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto r = build_profile(rig.model, std::nullopt, p0, p1, cfg());
  EXPECT_GE(r.stats.two_cam, int(X.size()) - 2);   // the end rows may fail to bracket
  double max_err = 0;
  for (const auto& p : r.points) max_err = std::max(max_err, nearest(X, v3(p)));
  EXPECT_LT(max_err, 0.05);
}

TEST(Profile, DisplacedCam1PeakIsUnmatchedNotWrong) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  size_t moved = 0;
  for (size_t i = 0, seen = 0; i < p1.size(); ++i)
    if (p1.reason[i] == Reason::Ok && seen++ == 100) { p1.pos[i] += 5.0; moved = i; break; }
  ASSERT_GT(moved, 0u);
  const auto r = build_profile(rig.model, rig.plane, p0, p1, cfg());
  EXPECT_EQ(r.stats.unmatched, 1);
  EXPECT_EQ(r.stats.two_cam, 199);
  EXPECT_EQ(r.stats.one_cam0, 1);   // the cam0 peak falls back to its ray ∩ plane (exact)
  EXPECT_EQ(r.stats.one_cam1, 1);   // the displaced cam1 peak, by itself, is a one-camera point
  for (const auto& p : r.points) {
    if (p.source == 2) { EXPECT_LT(nearest(X, v3(p)), kFloatTol); }   // no wrong two-camera point
  }
  int wrong = 0;
  for (const auto& p : r.points) wrong += nearest(X, v3(p)) > kFloatTol ? 1 : 0;
  EXPECT_EQ(wrong, 1);   // only the cam1-only point built from the displaced peak itself
}

TEST(Profile, PointOffPlaneIsRejected) {
  const auto rig = make_rig();
  // Near the image center: a 1 mm plane error shifts the predicted cam1 row by < 1 line there
  // (the search window is the predicted line +- 1).
  const auto X = plane_points(rig, 50, 15);
  ASSERT_EQ(X.size(), 50u);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  Plane shifted = rig.plane;   // the true points are 1 mm off this plane
  shifted.d += 1.0;
  shifted.rms_mm = 0.02;
  ProfileConfig c = cfg();
  c.match_radius_px = 20;      // the plane prediction is ~8 px off for a 1 mm plane error
  const auto r = build_profile(rig.model, shifted, p0, p1, c);
  EXPECT_EQ(r.stats.rejected_plane, 50);
  EXPECT_EQ(r.stats.two_cam, 0);
  EXPECT_EQ(r.stats.one_cam1, 0);   // the matched cam1 peaks are consumed, not reused as one-camera points
  EXPECT_TRUE(r.points.empty());
  // With a looser plane RMS they are accepted and show the drift.
  shifted.rms_mm = 0.5;
  const auto r2 = build_profile(rig.model, shifted, p0, p1, c);
  EXPECT_EQ(r2.stats.two_cam, 50);
  EXPECT_NEAR(r2.stats.plane_drift_mm, -1.0, 1e-6);
}

TEST(Profile, AllNoLaserGivesEmptyResultAndValidFiles) {
  const auto rig = make_rig();
  const auto p0 = peaks_from_points(rig, 0, {}, LineAxis::Rows), p1 = peaks_from_points(rig, 1, {}, LineAxis::Rows);
  for (const auto& pl : {std::optional<Plane>(rig.plane), std::optional<Plane>()}) {
    const auto r = build_profile(rig.model, pl, p0, p1, cfg());
    EXPECT_TRUE(r.points.empty());
    EXPECT_EQ(r.stats.two_cam + r.stats.one_cam0 + r.stats.one_cam1 + r.stats.rejected_plane + r.stats.unmatched, 0);
    EXPECT_EQ(r.stats.plane_drift_mm, 0.0);
    EXPECT_EQ(r.stats.gap_mean_mm, 0.0);
    EXPECT_EQ(r.stats.reasons_cam0[1], 1088);
    EXPECT_EQ(r.stats.reasons_cam1[1], 1088);
    EXPECT_EQ(r.stats.reasons_cam0[0], 0);
    const auto dir = std::filesystem::temp_directory_path() / "scanner_test_profile_empty";
    std::filesystem::remove_all(dir);
    write_profile(dir, 7, r, 12.5);
    EXPECT_TRUE(read_ply(dir / "step007.ply").empty());
    const std::string js = slurp(dir / "step007.json");
    EXPECT_EQ(js.find("nan"), std::string::npos);
    EXPECT_EQ(js.find("inf"), std::string::npos);
    EXPECT_NE(js.find("\"two_cam\": 0"), std::string::npos);
    EXPECT_NE(js.find("\"plane_drift_mm\": 0"), std::string::npos);
    EXPECT_NE(js.find("\"NoLaser\": 1088"), std::string::npos);
    EXPECT_NE(js.find("\"elapsed_ms\": 12.5"), std::string::npos);
  }
}

TEST(Profile, WriteProfileNonFiniteBecomesNull) {
  ProfileResult r;
  r.stats.plane_drift_mm = NAN;
  r.stats.gap_mean_mm = INFINITY;
  r.points.push_back({{1, 2, 3}, 0.5f, 2});
  const auto dir = std::filesystem::temp_directory_path() / "scanner_test_profile_null";
  write_profile(dir, 42, r, -INFINITY);
  const std::string js = slurp(dir / "step042.json");
  EXPECT_NE(js.find("\"plane_drift_mm\": null"), std::string::npos);
  EXPECT_NE(js.find("\"gap_mean_mm\": null"), std::string::npos);
  EXPECT_NE(js.find("\"elapsed_ms\": null"), std::string::npos);
  EXPECT_EQ(read_ply(dir / "step042.ply").size(), 1u);
}

TEST(Profile, NoiseMatchesExpectation) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows, 0.1, 1);
  const auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows, 0.1, 2);
  Plane pl = rig.plane;
  pl.rms_mm = 0.05;
  const auto r = build_profile(rig.model, pl, p0, p1, cfg());
  ASSERT_EQ(r.stats.two_cam, 200);
  // Truth of point i: same cam0 row; compare along the plane normal against the nearest truth point.
  double ss = 0;
  int n = 0;
  for (const auto& p : r.points) {
    if (p.source != 2) continue;
    double best = 1e30;
    cv::Vec3d bt;
    for (const auto& t : X) if (cv::norm(t - v3(p)) < best) { best = cv::norm(t - v3(p)); bt = t; }
    const double e = rig.plane.n.dot(v3(p) - bt);
    ss += e * e;
    ++n;
  }
  const double rms = std::sqrt(ss / n);
  std::printf("[Profile.NoiseMatchesExpectation] 0.1 px noise: depth error RMS along plane normal = %.5f mm (%d pts)\n",
              rms, n);
  EXPECT_GT(rms, 0.005);
  EXPECT_LT(rms, 0.1);
}
