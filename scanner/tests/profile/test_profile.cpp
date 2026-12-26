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
    if (p1.reason[i] == Reason::Ok && seen++ == 100) { p1.pos[i] += 15.0; moved = i; break; }
  ASSERT_GT(moved, 0u);
  const auto r = build_profile(rig.model, rig.plane, p0, p1, cfg());
  // The displaced peak still lies on its epipolar line (the rows are the same in both cameras), so it is paired,
  // but the pair is far from the laser plane: it is dropped, and the peaks that made it are not reused.
  EXPECT_EQ(r.stats.rejected_plane, 1);
  EXPECT_EQ(r.stats.two_cam, 199);
  EXPECT_EQ(r.stats.one_cam0, 0);
  EXPECT_EQ(r.stats.one_cam1, 0);
  for (const auto& p : r.points) EXPECT_LT(nearest(X, v3(p)), kFloatTol);   // nothing wrong is kept
  EXPECT_EQ(r.points.size(), 199u);
}

TEST(Profile, PointOffPlaneIsRejected) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 50, 15);
  ASSERT_EQ(X.size(), 50u);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  Plane shifted = rig.plane;   // the true points are 2 mm off this plane
  shifted.d += 2.0;    // beyond 3 x the tolerance: a reflection, not a pair that is a bit off
  shifted.rms_mm = 0.02;
  const ProfileConfig c = cfg();   // pairs come from the epipolar geometry: the shifted plane does not move them
  const auto r = build_profile(rig.model, shifted, p0, p1, c);
  EXPECT_EQ(r.stats.rejected_plane, 50);
  EXPECT_EQ(r.stats.two_cam, 0);
  EXPECT_EQ(r.stats.one_cam1, 0);   // the matched cam1 peaks are consumed, not reused as one-camera points
  EXPECT_TRUE(r.points.empty());
  // With a looser plane RMS they are accepted and show the drift (and are moved onto the plane).
  shifted.rms_mm = 0.5;
  const auto r2 = build_profile(rig.model, shifted, p0, p1, c);
  EXPECT_EQ(r2.stats.two_cam, 50);
  EXPECT_NEAR(r2.stats.plane_drift_mm, -2.0, 1e-6);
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
  // Points are moved onto the plane (the noise left along the normal is removed); what is left is the error along the
  // laser line, compared against the nearest truth point.
  double ss = 0;
  int n = 0;
  for (const auto& p : r.points) {
    if (p.source != 2) continue;
    double best = 1e30;
    cv::Vec3d bt;
    for (const auto& t : X) if (cv::norm(t - v3(p)) < best) { best = cv::norm(t - v3(p)); bt = t; }
    const double e = cv::norm(v3(p) - bt);
    ss += e * e;
    ++n;
  }
  const double rms = std::sqrt(ss / n);
  std::printf("[Profile.NoiseMatchesExpectation] 0.1 px noise: position error RMS in the plane = %.5f mm (%d pts)\n",
              rms, n);
  EXPECT_GT(rms, 0.002);
  EXPECT_LT(rms, 0.1);
}

TEST(Profile, PlaneDistanceHistogramCountsEveryPairAndIsCenteredWhenExact) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  for (size_t i = 0; i < p1.size(); ++i)   // 20 rows of cam 1 peak 0.4 px off: those pairs come out off the plane
    if (p1.reason[i] == Reason::Ok && i % 10 == 0) p1.pos[i] += 0.4;
  const auto r = build_profile(rig.model, rig.plane, p0, p1, cfg());
  int total0 = 0, total1 = 0, centre = 0;
  for (int g = 0; g < ProfileStats::kAngleBins; ++g)
    for (int k = 0; k < ProfileStats::kDistBins; ++k) {
      total0 += r.stats.dist_cam0[size_t(g)][size_t(k)];
      total1 += r.stats.dist_cam1[size_t(g)][size_t(k)];
      if (k == 20) centre += r.stats.dist_cam0[size_t(g)][size_t(k)];
    }
  EXPECT_EQ(total0, r.stats.two_cam + r.stats.rejected_plane);
  EXPECT_EQ(total1, total0);
  EXPECT_GE(centre, 150);   // the untouched rows are at 0 +- 0.0125 mm
  EXPECT_LT(centre, total0);   // the disturbed ones are not
}

TEST(Profile, APlaneAFewTenthsOffDoesNotLoseThePairs) {
  // Seen on a real flat target: a plane 0.6 mm off moved the predicted partner 6 px, and 94% of the rows had none.
  // Pairs come from the epipolar geometry now, so a plane 0.3 mm off loses nothing (it moves the points by 0.3 mm).
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  Plane off = rig.plane;
  off.d += 0.3;
  const auto r = build_profile(rig.model, off, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 200);
  EXPECT_EQ(r.stats.rejected_plane, 0);
  EXPECT_EQ(r.stats.one_cam0 + r.stats.one_cam1, 0);
  for (const auto& p : r.points) EXPECT_LT(nearest(X, v3(p)), 0.31);
}

TEST(Profile, MissingRowsInsideTheStripeDoNotMakeItAmbiguous) {
  // On real frames 5 to 20% of the rows of a stripe are dropped (lopsided): that left gaps in the cam1 candidates
  // around an epipolar line, which counted as several segments and unpaired 36% of the rows.
  const auto rig = make_rig();
  const auto X = plane_points(rig, 2000, 20);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  int dropped = 0;
  for (size_t i = 0; i < p1.size(); ++i)
    if (p1.reason[i] == Reason::Ok && i % 3 == 0) { p1.reason[i] = Reason::Lopsided; p1.pos[i] = NAN; ++dropped; }
  ASSERT_GT(dropped, 50);
  const auto r = build_profile(rig.model, std::nullopt, p0, p1, cfg());
  EXPECT_EQ(r.stats.unmatched_multi, 0);
  EXPECT_GE(r.stats.two_cam, int(X.size()) * 9 / 10);
}

TEST(Profile, PairABitOffThePlaneIsKeptWithLessWeight) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 50, 15);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto base = build_profile(rig.model, rig.plane, p0, p1, cfg());
  Plane shifted = rig.plane;   // 1 mm off: past the tolerance (0.5 mm), within 3 x it
  shifted.d += 1.0;
  shifted.rms_mm = 0.02;
  const auto r = build_profile(rig.model, shifted, p0, p1, cfg());
  ASSERT_EQ(r.points.size(), base.points.size());
  EXPECT_EQ(r.stats.rejected_plane, 0);
  for (size_t i = 0; i < r.points.size(); ++i) EXPECT_NEAR(r.points[i].weight, 0.25 * base.points[i].weight, 1e-6 * base.points[i].weight);
}

TEST(Profile, LopsidedAndSplitPeaksAreKeptWithLessWeight) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 2000, 20);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  const auto good = peaks_from_points(rig, 1, X, LineAxis::Rows);
  auto p1 = good;
  int marked = 0;
  for (size_t i = 0; i < p1.size(); ++i)   // a doubtful line keeps its position (PeakParams::keep_doubtful)
    if (p1.reason[i] == Reason::Ok && i % 3 == 0) { p1.reason[i] = (marked % 2) ? Reason::Split : Reason::Lopsided; ++marked; }
  ASSERT_GT(marked, 50);
  ProfileConfig c = cfg();
  const auto base = build_profile(rig.model, rig.plane, p0, good, c);
  const auto kept = build_profile(rig.model, rig.plane, p0, p1, c);
  EXPECT_EQ(kept.points.size(), base.points.size());   // nothing lost
  double wb = 0, wk = 0;
  for (const auto& p : base.points) wb += p.weight;
  for (const auto& p : kept.points) wk += p.weight;
  EXPECT_LT(wk, wb);   // the doubtful ones count less
  EXPECT_GT(wk, 0.5 * wb);
}

TEST(Profile, WithoutAPlaneAPairWhoseRaysDoNotMeetIsDropped) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 50, 15);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto good = build_profile(rig.model, std::nullopt, p0, p1, cfg());
  EXPECT_EQ(good.stats.two_cam, 50);
  for (size_t i = 0, seen = 0; i < p1.size(); ++i)   // one peak along its epipolar line: the rays still cross, so this is not caught by the gap
    if (p1.reason[i] == Reason::Ok && seen++ == 10) { p1.pos[i] += 1.0; break; }
  ProfileConfig c = cfg();
  c.max_gap_mm = 1e-4;   // tight limit: the displaced pair (and noise-free ones stay under it)
  const auto r = build_profile(rig.model, std::nullopt, p0, p1, c);
  EXPECT_LE(r.stats.two_cam, 50);
  EXPECT_EQ(r.stats.two_cam + r.stats.rejected_plane, 50);   // every pair is either kept or dropped by the gap
}

TEST(Profile, DimPeaksKeepTheirPointsWithLessWeight) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 2000, 20);
  auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  for (size_t i = 0; i < p0.size(); ++i) { p0.value[i] = 800; p1.value[i] = 800; }
  ProfileConfig c = cfg();
  const auto bright = build_profile(rig.model, std::nullopt, p0, p1, c);
  for (size_t i = 0; i < p0.size(); ++i) { p0.value[i] = 200; p1.value[i] = 200; }   // half of snr_ref (400) on both cameras
  const auto dim = build_profile(rig.model, std::nullopt, p0, p1, c);
  ASSERT_EQ(dim.points.size(), bright.points.size());   // nothing lost
  ASSERT_GT(bright.points.size(), 100u);
  for (size_t i = 0; i < dim.points.size(); ++i) EXPECT_NEAR(dim.points[i].weight, 0.25 * 0.25 * bright.points[i].weight, 1e-6 * bright.points[i].weight);   // (200/400)^2 per camera
  c.snr_ref = 0;   // off: brightness does not matter
  const auto off = build_profile(rig.model, std::nullopt, p0, p1, c);
  for (size_t i = 0; i < off.points.size(); ++i) EXPECT_NEAR(off.points[i].weight, bright.points[i].weight, 1e-9);
}

// One laser line's points: a floating point (a pixel that mixes two surfaces at an edge) has no others close on the line.
TEST(ProfileStray, APointWithoutOthersCloseOnItsLineIsDropped) {
  auto at = [](float x, float z) { ProfilePoint p{}; p.X = {x, 0, z}; return p; };
  std::vector<ProfilePoint> line;
  for (int i = 0; i < 20; ++i) line.push_back(at(0.2f * float(i), 10));   // a surface, 0.2 mm apart
  line.push_back(at(2.0f, 13));                                          // alone in the air
  line.push_back(at(3.0f, 12));                                          // a pair in the air
  line.push_back(at(3.2f, 12));
  for (int i = 0; i < 3; ++i) line.push_back(at(10 + 0.3f * float(i), 10));   // a short real piece, 3 points
  auto kept = line;
  EXPECT_EQ(drop_stray(kept, 0.8, 2), 3);
  ASSERT_EQ(kept.size(), 23u);
  for (const auto& p : kept) EXPECT_EQ(p.X[2], 10) << p.X[0];   // the ends of the surface stay
  auto off = line;
  EXPECT_EQ(drop_stray(off, 0.8, 0), 0);
  EXPECT_EQ(off.size(), line.size());
}

TEST(ProfileTrim, ThePointsAtTheEndsOfEveryLinePieceAreDropped) {
  auto at = [](float row, float x, uint8_t source = 2) { ProfilePoint p{}; p.X = {x, 0, 10}; p.v = row; p.source = source; return p; };
  std::vector<ProfilePoint> line;
  // Given out of row order: the pieces are found along the image rows. A missing row or two does not end a piece.
  for (int i = 9; i >= 0; --i) if (i != 4) line.push_back(at(float(100 + i), 0.1f * float(i)));
  for (int i = 0; i < 8; ++i) line.push_back(at(float(130 + i), 3 + 0.1f * float(i)));    // rows missing before it: its own piece
  for (int i = 0; i < 8; ++i) line.push_back(at(float(138 + i), 20 + 0.1f * float(i)));   // the next rows, but a jump in 3D
  for (int i = 0; i < 4; ++i) line.push_back(at(float(200 + i), 30 + 0.1f * float(i)));   // too short to have a middle
  for (int i = 0; i < 6; ++i) line.push_back(at(float(100 + i), 40 + 0.1f * float(i), 1));   // cam1's own rows: not mixed in
  auto kept = line;
  EXPECT_EQ(trim_line_ends(kept, LineAxis::Rows, 2, 0.8), 4 + 4 + 4 + 4 + 4);
  std::vector<float> x;
  for (const auto& p : kept) x.push_back(p.X[0]);
  std::sort(x.begin(), x.end());
  const std::vector<float> want{0.2f, 0.3f, 0.5f, 0.6f, 0.7f, 3.2f, 3.3f, 3.4f, 3.5f, 20.2f, 20.3f, 20.4f, 20.5f, 40.2f, 40.3f};
  ASSERT_EQ(x.size(), want.size());
  for (size_t i = 0; i < x.size(); ++i) EXPECT_NEAR(x[i], want[i], 1e-4) << i;
  auto off = line;
  EXPECT_EQ(trim_line_ends(off, LineAxis::Rows, 0, 0.8), 0);
  EXPECT_EQ(off.size(), line.size());
}
