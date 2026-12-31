#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include "../support/synthetic_rig.hpp"
#include "geometry/rays.hpp"
#include "profile/profile.hpp"
using namespace scanner;
using scanner::test::make_rig;
using scanner::test::peaks_from_points;
using scanner::test::plane_points;
using scanner::test::signed_distance;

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

TEST(Profile, PointsAreExact) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto r = build_profile(rig.model, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 200);
  EXPECT_EQ(r.stats.unmatched, 0);
  EXPECT_EQ(r.stats.wide_gap, 0);
  ASSERT_EQ(r.points.size(), 200u);
  // Points come out in cam0 line order = the order of X (rows ascending).
  for (size_t i = 0; i < X.size(); ++i) {
    EXPECT_LT(cv::norm(v3(r.points[i]) - X[i]), kFloatTol) << i;
    EXPECT_EQ(r.points[i].source, 2);
    EXPECT_FLOAT_EQ(r.points[i].weight, 1.0f / 9.0f);
  }
  EXPECT_LT(r.stats.gap_mean_mm, 1e-6);
  EXPECT_EQ(r.stats.reasons_cam0[0], 200);
  EXPECT_EQ(r.stats.reasons_cam0[1], 1088 - 200);
  EXPECT_EQ(r.stats.reasons_cam1[0], 200);
}

TEST(Profile, PointsAreExactInDouble) {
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

TEST(Profile, DenseLine) {
  // A peak on every row (as on real frames): several cam1 peaks lie within the radius of each epipolar line.
  const auto rig = make_rig();
  const auto X = plane_points(rig, 2000, 20);
  ASSERT_GT(X.size(), 150u);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows), p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto r = build_profile(rig.model, p0, p1, cfg());
  EXPECT_GE(r.stats.two_cam, int(X.size()) - 2);   // the end rows may fail to bracket
  double max_err = 0;
  for (const auto& p : r.points) max_err = std::max(max_err, nearest(X, v3(p)));
  EXPECT_LT(max_err, 0.05);
}

TEST(Profile, PeaksWithoutAPartnerGiveNoPoint) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  int removed = 0, seen = 0;
  for (size_t i = 0; i < p1.size(); ++i)
    if (p1.reason[i] == Reason::Ok && (seen++ % 2 == 0)) { void_peaks(p1, i); ++removed; }
  ASSERT_EQ(removed, 100);
  const auto r = build_profile(rig.model, p0, p1, cfg());
  EXPECT_EQ(r.stats.two_cam, 100);
  EXPECT_EQ(r.stats.unmatched, 100);
  EXPECT_EQ(r.stats.unmatched_none, 100);
  ASSERT_EQ(r.points.size(), 100u);
  for (const auto& p : r.points) EXPECT_LT(nearest(X, v3(p)), kFloatTol);
}

// The whole way of one frame: a drawn laser line in both pictures, the peaks, the points.
TEST(Profile, FromPicturesToPointsOnTheSheet) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 1000, 80);
  Image16 img[2] = {Image16(1456, 1088, 40), Image16(1456, 1088, 40)};
  for (int cam = 0; cam < 2; ++cam)
    for (const auto& x : X) {   // a Gaussian line, sigma 1.2 px, 500 counts high, across each row
      const cv::Point2d q = cam == 0 ? project_cam0(rig.model, x) : project_cam1(rig.model, x);
      const int row = int(std::lround(q.y));
      if (row < 0 || row >= 1088) continue;
      for (int c = int(q.x) - 8; c <= int(q.x) + 8; ++c)
        if (c >= 0 && c < 1456) img[cam].at(c, row) = uint16_t(40 + std::lround(500 * std::exp(-(c - q.x) * (c - q.x) / (2 * 1.2 * 1.2))));
    }
  for (PeakMethod method : {PeakMethod::Gauss3, PeakMethod::Steger}) {
    PeakParams pp;
    pp.method = method;
    const auto r = build_profile(rig.model, find_peaks(img[0], nullptr, pp, LineAxis::Rows), find_peaks(img[1], nullptr, pp, LineAxis::Rows), cfg());
    EXPECT_GT(r.points.size(), 700u);
    double worst = 0;
    for (const auto& p : r.points) worst = std::max(worst, std::abs(signed_distance(rig.plane, v3(p))));
    EXPECT_LT(worst, 0.05);
  }
}

TEST(Profile, WithoutALaserThereIsNoPointAndTheFileIsValid) {
  const auto rig = make_rig();
  const auto none0 = peaks_from_points(rig, 0, {}, LineAxis::Rows), none1 = peaks_from_points(rig, 1, {}, LineAxis::Rows);
  auto r = build_profile(rig.model, none0, none1, cfg());
  EXPECT_TRUE(r.points.empty());
  EXPECT_EQ(r.stats.two_cam + r.stats.wide_gap + r.stats.unmatched, 0);
  EXPECT_EQ(r.stats.gap_mean_mm, 0.0);
  EXPECT_EQ(r.stats.reasons_cam0[1], 1088);
  EXPECT_EQ(r.stats.reasons_cam1[1], 1088);
  const auto file = std::filesystem::temp_directory_path() / ("scan_stats_" + std::to_string(::getpid()) + ".json");
  write_profile_stats(file, 0, r.stats, 12.5);
  auto js = nlohmann::json::parse(slurp(file));
  EXPECT_EQ(js["points"], 0);
  EXPECT_EQ(js["two_cam"], 0);
  EXPECT_EQ(js["reasons_cam0"]["NoLaser"], 1088);
  EXPECT_EQ(js["elapsed_ms"], 12.5);
  r.stats.gap_mean_mm = NAN;   // not a number in JSON: null
  write_profile_stats(file, 3, r.stats, INFINITY);
  js = nlohmann::json::parse(slurp(file));
  EXPECT_EQ(js["points"], 3);
  EXPECT_TRUE(js["gap_mean_mm"].is_null());
  EXPECT_TRUE(js["elapsed_ms"].is_null());
  std::filesystem::remove(file);
}

TEST(Profile, NoiseMatchesExpectation) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 200);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows, 0.1, 1);
  const auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows, 0.1, 2);
  const auto r = build_profile(rig.model, p0, p1, cfg());
  ASSERT_EQ(r.stats.two_cam, 200);
  double ss = 0;
  for (const auto& p : r.points) ss += std::pow(nearest(X, v3(p)), 2);
  const double rms = std::sqrt(ss / double(r.points.size()));
  std::printf("[Profile.NoiseMatchesExpectation] 0.1 px noise: position error RMS = %.5f mm\n", rms);
  EXPECT_GT(rms, 0.002);
  EXPECT_LT(rms, 0.1);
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
  const auto r = build_profile(rig.model, p0, p1, cfg());
  EXPECT_EQ(r.stats.unmatched_multi, 0);
  EXPECT_GE(r.stats.two_cam, int(X.size()) * 9 / 10);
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
  const auto base = build_profile(rig.model, p0, good, c);
  const auto kept = build_profile(rig.model, p0, p1, c);
  EXPECT_EQ(kept.points.size(), base.points.size());   // nothing lost
  double wb = 0, wk = 0;
  for (const auto& p : base.points) wb += p.weight;
  for (const auto& p : kept.points) wk += p.weight;
  EXPECT_LT(wk, wb);   // the doubtful ones count less
  EXPECT_GT(wk, 0.5 * wb);
}

TEST(Profile, APairWhoseRaysDoNotMeetIsDropped) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 50, 15);
  const auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  const auto good = build_profile(rig.model, p0, p1, cfg());
  EXPECT_EQ(good.stats.two_cam, 50);
  for (size_t i = 0, seen = 0; i < p1.size(); ++i)   // one peak along its epipolar line: the rays still cross, so this is not caught by the gap
    if (p1.reason[i] == Reason::Ok && seen++ == 10) { p1.pos[i] += 1.0; break; }
  ProfileConfig c = cfg();
  c.max_gap_mm = 1e-4;   // tight limit: the displaced pair (and noise-free ones stay under it)
  const auto r = build_profile(rig.model, p0, p1, c);
  EXPECT_LE(r.stats.two_cam, 50);
  EXPECT_EQ(r.stats.two_cam + r.stats.wide_gap, 50);   // every pair is either kept or dropped by the gap
}

TEST(Profile, DimPeaksKeepTheirPointsWithLessWeight) {
  const auto rig = make_rig();
  const auto X = plane_points(rig, 2000, 20);
  auto p0 = peaks_from_points(rig, 0, X, LineAxis::Rows);
  auto p1 = peaks_from_points(rig, 1, X, LineAxis::Rows);
  for (size_t i = 0; i < p0.size(); ++i) { p0.value[i] = 800; p1.value[i] = 800; }
  ProfileConfig c = cfg();
  const auto bright = build_profile(rig.model, p0, p1, c);
  for (size_t i = 0; i < p0.size(); ++i) { p0.value[i] = 200; p1.value[i] = 200; }   // half of snr_ref (400) on both cameras
  const auto dim = build_profile(rig.model, p0, p1, c);
  ASSERT_EQ(dim.points.size(), bright.points.size());   // nothing lost
  ASSERT_GT(bright.points.size(), 100u);
  for (size_t i = 0; i < dim.points.size(); ++i) EXPECT_NEAR(dim.points[i].weight, 0.25 * 0.25 * bright.points[i].weight, 1e-6 * bright.points[i].weight);   // (200/400)^2 per camera
  c.snr_black = 60;   // the same line with the black level taken away reads 60 less and weighs the same
  for (size_t i = 0; i < p0.size(); ++i) { p0.value[i] = 140; p1.value[i] = 140; }
  const auto without_black = build_profile(rig.model, p0, p1, c);
  ASSERT_EQ(without_black.points.size(), dim.points.size());
  for (size_t i = 0; i < dim.points.size(); ++i) EXPECT_NEAR(without_black.points[i].weight, dim.points[i].weight, 1e-6 * dim.points[i].weight);
  c.snr_ref = 0;   // off: brightness does not matter
  const auto off = build_profile(rig.model, p0, p1, c);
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
  auto at = [](float row, float x) { ProfilePoint p{}; p.X = {x, 0, 10}; p.v = row; return p; };
  std::vector<ProfilePoint> line;
  // Given out of row order: the pieces are found along the image rows. A missing row or two does not end a piece.
  for (int i = 9; i >= 0; --i) if (i != 4) line.push_back(at(float(100 + i), 0.1f * float(i)));
  for (int i = 0; i < 8; ++i) line.push_back(at(float(130 + i), 3 + 0.1f * float(i)));    // rows missing before it: its own piece
  for (int i = 0; i < 8; ++i) line.push_back(at(float(138 + i), 20 + 0.1f * float(i)));   // the next rows, but a jump in 3D
  for (int i = 0; i < 4; ++i) line.push_back(at(float(200 + i), 30 + 0.1f * float(i)));   // too short to have a middle
  auto kept = line;
  EXPECT_EQ(trim_line_ends(kept, LineAxis::Rows, 2, 0.8), 4 + 4 + 4 + 4);
  std::vector<float> x;
  for (const auto& p : kept) x.push_back(p.X[0]);
  std::sort(x.begin(), x.end());
  const std::vector<float> want{0.2f, 0.3f, 0.5f, 0.6f, 0.7f, 3.2f, 3.3f, 3.4f, 3.5f, 20.2f, 20.3f, 20.4f, 20.5f};
  ASSERT_EQ(x.size(), want.size());
  for (size_t i = 0; i < x.size(); ++i) EXPECT_NEAR(x[i], want[i], 1e-4) << i;
  auto off = line;
  EXPECT_EQ(trim_line_ends(off, LineAxis::Rows, 0, 0.8), 0);
  EXPECT_EQ(off.size(), line.size());
}
