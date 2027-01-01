#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <iostream>
#include <random>
#include <opencv2/imgcodecs.hpp>
#include <nlohmann/json.hpp>
#include "laser/peaks.hpp"
using namespace scanner;
using nlohmann::json;

namespace {
const std::string kDir = std::string(SCANNER_TEST_DATA) + "/peaks/";

Image16 load_pgm(const std::string& path) {
  cv::Mat m = cv::imread(path, cv::IMREAD_UNCHANGED);
  EXPECT_FALSE(m.empty()) << path;
  EXPECT_EQ(m.type(), CV_16UC1) << path;
  Image16 im(m.cols, m.rows);
  for (int y = 0; y < m.rows; ++y)
    for (int x = 0; x < m.cols; ++x) im.at(x, y) = m.at<uint16_t>(y, x);
  return im;
}

PeakParams params_from(const json& j) {
  PeakParams p;
  p.threshold = j["threshold"]; p.min_contrast = j["min_contrast"];
  p.second_peak_ratio = j["second_peak_ratio"]; p.split_radius = j["split_radius"];
  p.far_peak_ratio = j["far_peak_ratio"]; p.max_asymmetry = j["max_asymmetry"];
  p.asym_slack = j["asym_slack"]; p.max_run = j["max_run"]; p.auto_fwhm = j["auto_fwhm"];
  p.sat_level = j["sat_level"];
  p.reject_saturated = true;   // what the Python reference does
  p.tail_level = 0; p.smooth_px = 0;   // the reference takes the center from the part above half height
  p.sat_max_fwhm = j["sat_max_fwhm"].is_null() ? NAN : j["sat_max_fwhm"].get<double>();
  const std::string m = j["method"];
  p.method = m == "gauss3" ? PeakMethod::Gauss3 : m == "auto" ? PeakMethod::Auto : PeakMethod::Centroid;
  return p;
}

void check_case(const std::string& name) {
  json j;
  { std::ifstream f(kDir + name + ".json"); ASSERT_TRUE(f.good()) << name; f >> j; }
  Image16 on = load_pgm(kDir + name + "_on.pgm");
  Image16 off;
  if (j["has_off"].get<bool>()) off = load_pgm(kDir + name + "_off.pgm");
  Peaks pk = find_peaks(on, off.empty() ? nullptr : &off, params_from(j["params"]), LineAxis::Rows);
  ASSERT_EQ(pk.size(), j["reason"].size());
  int ok_lines = 0;
  for (size_t i = 0; i < pk.size(); ++i) {
    SCOPED_TRACE(name + " line " + std::to_string(i));
    ASSERT_EQ(int(pk.reason[i]), j["reason"][i].get<int>());
    ASSERT_EQ(pk.col[i], j["col"][i].get<int>());
    ASSERT_EQ(int(pk.clipped[i]), j["clipped"][i].get<int>());
    ASSERT_EQ(pk.width[i], j["width"][i].get<int>());
    if (pk.reason[i] == Reason::Ok) {
      ++ok_lines;
      ASSERT_FALSE(j["pos"][i].is_null());
      ASSERT_NEAR(pk.pos[i], j["pos"][i].get<double>(), 0.01);
      ASSERT_NEAR(pk.fwhm[i], j["fwhm"][i].get<double>(), 0.01);
    } else {
      ASSERT_TRUE(std::isnan(pk.pos[i]));
      ASSERT_TRUE(j["pos"][i].is_null());
    }
  }
  std::cout << name << ": " << ok_lines << "/" << pk.size() << " ok lines compared\n";
}

Image16 synth(int w, int h, bool vertical_line, uint32_t seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0, 4);
  Image16 im(w, h);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      double c = vertical_line ? 0.5 * w + 30 * std::sin(y / 40.0) : 0.5 * h + 30 * std::sin(x / 40.0);
      double d = vertical_line ? x - c : y - c;
      double v = 40 + 600 * std::exp(-0.5 * d * d / 2.0) + noise(rng);
      im.at(x, y) = uint16_t(std::clamp(v, 0.0, 1023.0));
    }
  return im;
}
}  // namespace

#define GOLDEN(id, name) TEST(Peaks, Golden_##id) { check_case(name); }
GOLDEN(gauss_w1_5, "gauss_w1.5")
GOLDEN(gauss_w3, "gauss_w3")
GOLDEN(gauss_w5, "gauss_w5")
GOLDEN(gauss_w8, "gauss_w8")
GOLDEN(clipped_w2, "clipped_w2")
GOLDEN(clipped_w7, "clipped_w7")
GOLDEN(split, "split")
GOLDEN(lopsided, "lopsided")
GOLDEN(dark, "dark")
GOLDEN(with_background, "with_background")
GOLDEN(method_gauss3_w2, "method_gauss3_w2")
GOLDEN(method_auto_w2, "method_auto_w2")
GOLDEN(method_auto_w6, "method_auto_w6")

TEST(Peaks, ColsAxisEqualsTransposedRows) {
  Image16 a = load_pgm(kDir + "gauss_w3_on.pgm");
  Image16 t(a.height, a.width);
  for (int y = 0; y < a.height; ++y)
    for (int x = 0; x < a.width; ++x) t.at(y, x) = a.at(x, y);
  PeakParams p;
  Peaks r = find_peaks(a, nullptr, p, LineAxis::Rows);
  Peaks c = find_peaks(t, nullptr, p, LineAxis::Cols);
  ASSERT_EQ(r.size(), c.size());
  EXPECT_EQ(c.axis, LineAxis::Cols);
  for (size_t i = 0; i < r.size(); ++i) {
    EXPECT_EQ(r.reason[i], c.reason[i]);
    EXPECT_EQ(r.col[i], c.col[i]);
    if (r.reason[i] == Reason::Ok) { EXPECT_DOUBLE_EQ(r.pos[i], c.pos[i]); }
  }
}

TEST(Peaks, AllDarkGivesNoLaserEverywhere) {
  Image16 im(300, 50, 30);
  Peaks pk = find_peaks(im, nullptr, PeakParams{}, LineAxis::Rows);
  for (size_t i = 0; i < pk.size(); ++i) {
    EXPECT_EQ(pk.reason[i], Reason::NoLaser);
    EXPECT_TRUE(std::isnan(pk.pos[i]));
  }
}

TEST(Peaks, LineAtImageEdgeIsNoLaser) {
  Image16 im(100, 20, 40);
  for (int y = 0; y < 20; ++y) { im.at(1, y) = 800; im.at(0, y) = 300; im.at(2, y) = 300; }
  Peaks pk = find_peaks(im, nullptr, PeakParams{}, LineAxis::Rows);
  for (size_t i = 0; i < pk.size(); ++i) EXPECT_EQ(pk.reason[i], Reason::NoLaser);
}

TEST(Peaks, FullFrameTiming) {
  Image16 im = synth(1456, 1088, false, 7);  // horizontal line -> one peak per column
  PeakParams p;
  find_peaks(im, nullptr, p, LineAxis::Cols);  // warm-up
  auto t0 = std::chrono::steady_clock::now();
  Peaks pk = find_peaks(im, nullptr, p, LineAxis::Cols);
  double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
  std::cout << "find_peaks 1456x1088 Cols: " << ms << " ms\n";
  int ok = 0;
  for (auto r : pk.reason) ok += r == Reason::Ok;
  EXPECT_GT(ok, 1400);
  EXPECT_LT(ms, 100.0);
}

// The first pass of find_peaks skips every line whose brightest pixel does not exceed the threshold.
TEST(Peaks, LineAtTheThresholdIsNoLaserAndKeepsTheFirstBrightestPixel) {
  PeakParams p;   // threshold 160
  Image16 on(64, 3, 70);
  on.at(5, 0) = 160; on.at(9, 0) = 160;   // row 0: equal to the threshold twice, never above it
  for (int x = 28; x <= 36; ++x) on.at(x, 1) = uint16_t(70 + 400 - 90 * std::abs(x - 32));   // row 1: a real line
  const Peaks r = find_peaks(on, nullptr, p, LineAxis::Rows);
  EXPECT_EQ(r.reason[0], Reason::NoLaser);
  EXPECT_EQ(r.col[0], 5);                  // the first of the equal maxima, as the full analysis reports it
  EXPECT_TRUE(std::isnan(r.pos[0]));
  EXPECT_EQ(r.reason[2], Reason::NoLaser);
  EXPECT_EQ(r.reason[1], Reason::Ok);
  EXPECT_NEAR(r.pos[1], 32.0, 0.2);
  // With a background frame the comparison is on the difference.
  const Image16 off = on;                  // the same picture as background: the difference is zero everywhere
  const Peaks d = find_peaks(on, &off, p, LineAxis::Rows);
  for (int i = 0; i < 3; ++i) EXPECT_EQ(d.reason[i], Reason::NoLaser);
}

TEST(Peaks, RoiKeepsALineThatAnotherBrightSpotWouldSplit) {
  Image16 im(400, 20, 30);
  for (int y = 0; y < 20; ++y) {
    for (int dx = -2; dx <= 2; ++dx) im.at(100 + dx, y) = 800 - 100 * std::abs(dx);
    for (int dx = -2; dx <= 2; ++dx) im.at(300 + dx, y) = 800 - 100 * std::abs(dx);   // a dot, a reflection
  }
  PeakParams p;
  Peaks whole = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (size_t i = 0; i < whole.size(); ++i) EXPECT_EQ(whole.reason[i], Reason::Split);
  LaserRoi roi{std::vector<int>(20, 60), std::vector<int>(20, 160)};
  Peaks cut = find_peaks(im, nullptr, p, LineAxis::Rows, &roi);
  for (size_t i = 0; i < cut.size(); ++i) {
    EXPECT_EQ(cut.reason[i], Reason::Ok);
    EXPECT_NEAR(cut.pos[i], 100.0, 1e-6);
    EXPECT_EQ(cut.col[i], 100);
  }
  roi.hi[3] = roi.lo[3];   // an empty range: no laser in that row
  EXPECT_EQ(find_peaks(im, nullptr, p, LineAxis::Rows, &roi).reason[3], Reason::NoLaser);
}

TEST(Peaks, ClippedLineIsKeptAndCenteredByItsEdges) {
  Image16 im(200, 10, 30);
  for (int y = 0; y < 10; ++y)
    for (int x = 0; x < 200; ++x) {   // a clipped line: flat 1023 from 100 to 102, slopes of 700 around it
      const double d = x < 100 ? 100 - x : x > 102 ? x - 102 : 0;
      im.at(x, y) = uint16_t(std::clamp(1023.0 - 700.0 * d, 30.0, 1023.0));
    }
  PeakParams p;
  p.reject_saturated = true;
  for (size_t i = 0; i < 10; ++i) EXPECT_EQ(find_peaks(im, nullptr, p, LineAxis::Rows).reason[i], Reason::Saturated);
  p.reject_saturated = false;
  Peaks pk = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (size_t i = 0; i < 10; ++i) {
    EXPECT_EQ(pk.reason[i], Reason::Ok);
    EXPECT_NEAR(pk.pos[i], 101.0, 0.3);
  }
}

TEST(Peaks, DoubtfulLineKeepsItsPositionOnlyWhenAsked) {
  // A laser line at x = 100 and a second, as bright spot 20 px away (a reflection): the line is Split.
  Image16 im(300, 20, 40);
  for (int y = 0; y < 20; ++y) {
    for (int dx = -1; dx <= 1; ++dx) { im.at(100 + dx, y) = dx == 0 ? 800 : 500; im.at(120 + dx, y) = dx == 0 ? 800 : 500; }
  }
  PeakParams p;
  Peaks strict = find_peaks(im, nullptr, p, LineAxis::Rows);
  p.keep_doubtful = true;
  Peaks kept = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (size_t i = 0; i < kept.size(); ++i) {
    EXPECT_EQ(strict.reason[i], Reason::Split);
    EXPECT_TRUE(std::isnan(strict.pos[i]));
    EXPECT_EQ(kept.reason[i], Reason::Split);   // still counted as split
    EXPECT_NEAR(kept.pos[i], 100.0, 0.5);       // but it has a position
  }
}

namespace {
// A thin laser line as the cameras see it (about 4 px wide at half height, on a background of 90 counts), slanted across the
// rows, with pixel noise and speckle. Returns the rms of the found position against the true one.
double line_error_px(const PeakParams& p, double noise_counts, double speckle, int min_rows = 580) {
  std::mt19937 rng(11);
  std::normal_distribution<double> n(0, 1);
  Image16 im(200, 600, 0);
  auto center = [](int y) { return 90.0 + 0.05 * y; };
  for (int y = 0; y < 600; ++y)
    for (int x = 0; x < 200; ++x) {
      const double d = x - center(y);
      const double v = 90 + 750 * std::exp(-0.5 * d * d / (1.7 * 1.7)) * (1 + speckle * n(rng)) + noise_counts * n(rng);
      im.at(x, y) = uint16_t(std::clamp(v, 0.0, 1023.0));
    }
  const Peaks pk = find_peaks(im, nullptr, p, LineAxis::Rows);
  double s = 0; int count = 0;
  for (int y = 5; y < 595; ++y) {
    if (pk.reason[size_t(y)] != Reason::Ok) continue;
    const double e = pk.pos[size_t(y)] - center(y);
    s += e * e; ++count;
  }
  EXPECT_GT(count, min_rows);
  return std::sqrt(s / count);
}
}  // namespace

TEST(Peaks, TheFaintSidesAndTheNeighborRowsCutTheNoise) {
  PeakParams half;   // the earlier way: the part above half height, one row at a time
  half.threshold = 300; half.method = PeakMethod::Auto; half.tail_level = 0; half.smooth_px = 0;
  PeakParams now;
  now.threshold = 300; now.method = PeakMethod::Auto;
  const double before = line_error_px(half, 12, 0.12), after = line_error_px(now, 12, 0.12);
  std::printf("line position error: %.3f px before, %.3f px now\n", before, after);
  EXPECT_LT(after, 0.6 * before);
}

TEST(Peaks, ASlantedCleanLineStaysWhereItIs) {
  PeakParams p; p.threshold = 300; p.method = PeakMethod::Auto;
  EXPECT_LT(line_error_px(p, 0, 0), 0.03);
}

TEST(Peaks, StegerCutsTheSpeckleAndStaysOnASlantedLine) {
  PeakParams tail; tail.threshold = 300;
  PeakParams ridge = tail; ridge.method = PeakMethod::Steger;
  // strong speckle: the shape checks call more rows lopsided, for both methods
  const double t = line_error_px(tail, 12, 0.3, 500), r = line_error_px(ridge, 12, 0.3, 500);
  std::printf("speckled line error: tail %.3f px, steger %.3f px\n", t, r);
  EXPECT_LT(r, 0.7 * t);
  EXPECT_LT(line_error_px(ridge, 0, 0), 0.03);
}

TEST(Peaks, StegerOnA45DegreeLineAndInBothAxes) {
  Image16 im(300, 300, 0), tr(300, 300, 0);
  auto center = [](int y) { return 20.3 + 0.8 * y; };
  for (int y = 0; y < 300; ++y)
    for (int x = 0; x < 300; ++x) {
      const double d = (x - center(y)) / std::hypot(1.0, 0.8);   // distance across the line
      im.at(x, y) = tr.at(y, x) = uint16_t(60 + 700 * std::exp(-0.5 * d * d / 4.0));
    }
  PeakParams p; p.method = PeakMethod::Steger;
  const Peaks a = find_peaks(im, nullptr, p, LineAxis::Rows), b = find_peaks(tr, nullptr, p, LineAxis::Cols);
  for (size_t y = 15; y < 285; ++y) {
    ASSERT_EQ(a.reason[y], Reason::Ok);
    EXPECT_NEAR(a.pos[y], center(int(y)), 0.03);
    EXPECT_NEAR(a.pos[y], b.pos[y], 1e-6);
  }
}

// The room light: black level 60, a slope, a bright patch beside the line; the laser: 40 counts, 4 px wide, slanted.
TEST(Peaks, ADimLineIsFoundWithTheRoomLightTakenAway) {
  Image16 off(300, 60), on(300, 60);
  std::mt19937 rng(7);
  std::normal_distribution<double> noise(0, 1.0);
  auto line_at = [](int y) { return 120.0 + 0.3 * y; };
  for (int y = 0; y < 60; ++y)
    for (int x = 0; x < 300; ++x) {
      const double room = 60 + 0.1 * x + (x > 200 && x < 240 ? 150 : 0), d = x - line_at(y);
      off.at(x, y) = uint16_t(std::lround(room));
      on.at(x, y) = uint16_t(std::lround(room + noise(rng) + 40 * std::exp(-0.5 * d * d / (1.7 * 1.7))));
    }
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 2.5; p.threshold = 120;
  const Peaks raw = find_peaks(on, nullptr, p, LineAxis::Rows);
  p.threshold = 30;
  const Peaks pk = find_peaks(on, &off, p, LineAxis::Rows);
  int raw_ok = 0;
  for (int y = 0; y < 60; ++y) {
    raw_ok += raw.reason[size_t(y)] == Reason::Ok && std::fabs(raw.pos[size_t(y)] - line_at(y)) < 1;
    ASSERT_EQ(pk.reason[size_t(y)], Reason::Ok) << y;
    if (y >= 8 && y < 52) { EXPECT_NEAR(pk.pos[size_t(y)], line_at(y), 0.25) << y; }   // at the border the smoothing sees one side only
    EXPECT_NEAR(pk.value[size_t(y)], 40, 5) << y;
    EXPECT_NEAR(pk.fwhm[size_t(y)], 4.0, 1.0) << y;   // the laser's own width, not that of the light under it
  }
  EXPECT_EQ(raw_ok, 0);
}

// A line, 4 px wide, that jumps 3 px to the side between lines 29 and 30: a horizontal edge of the object.
static Image16 stepped_line(double slope = 0, double jump = 3) {
  Image16 im(120, 60);
  for (int y = 0; y < 60; ++y)
    for (int x = 0; x < 120; ++x) {
      const double d = x - (50.3 + slope * y + (y >= 30 ? jump : 0));
      im.at(x, y) = uint16_t(std::lround(60 + 600 * std::exp(-0.5 * d * d / (1.7 * 1.7))));
    }
  return im;
}

TEST(Peaks, StegerWithoutSmoothingAlongTheLineKeepsAStep) {
  const Image16 im = stepped_line();
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 1.0; p.steger_along = 0;
  const Peaks sharp = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (int y = 0; y < 60; ++y) EXPECT_NEAR(sharp.pos[size_t(y)], y < 30 ? 50.3 : 53.3, 0.03) << y;
  p.steger_sigma = 2.5; p.steger_along = 2.5;
  const Peaks soft = find_peaks(im, nullptr, p, LineAxis::Rows);
  EXPECT_GT(soft.pos[29], 50.9);   // the lines beside the step are pulled to the other side
  EXPECT_LT(soft.pos[30], 52.7);
}

TEST(Peaks, StegerFindsASlantedLineWithEverySmoothing) {
  const Image16 im = stepped_line(0.6, 0);
  PeakParams p;
  p.method = PeakMethod::Steger;
  for (const auto& [across, along] : {std::pair{1.0, 0.0}, {1.0, 1.2}, {1.5, 1.2}, {1.0, 2.5}, {2.5, 2.5}}) {
    p.steger_sigma = across; p.steger_along = along;
    const Peaks pk = find_peaks(im, nullptr, p, LineAxis::Rows);
    for (int y = 8; y < 52; ++y) EXPECT_NEAR(pk.pos[size_t(y)], 50.3 + 0.6 * y, 0.05) << across << " x " << along << " line " << y;
  }
}

TEST(Peaks, StegerAlongUnsetIsTheSameAsAcross) {
  const Image16 im = stepped_line(0.2);
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 2.5;
  const Peaks a = find_peaks(im, nullptr, p, LineAxis::Rows);
  p.steger_along = 2.5;
  const Peaks b = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (size_t y = 0; y < 60; ++y) EXPECT_EQ(a.pos[y], b.pos[y]) << y;
}

TEST(Peaks, TheRoomLightAloneIsNoLaser) {
  Image16 off(300, 40, 60);
  for (int y = 0; y < 40; ++y) for (int x = 100; x < 110; ++x) off.at(x, y) = 900;
  PeakParams p;
  p.threshold = 30;
  const Peaks pk = find_peaks(off, &off, p, LineAxis::Rows);
  for (Reason r : pk.reason) EXPECT_EQ(r, Reason::NoLaser);
}

// Glitter on the disc (black part, 2027-01-01): each speck is the brightest pixel of its row, now on the line's row, now where no line is.
TEST(Peaks, SpecksAreDroppedAndTheLineBesideThemIsFoundAgain) {
  Image16 im(400, 120);
  auto x_of = [](int y) { return 150.3 + 0.5 * y; };
  for (int y = 20; y < 100; ++y)
    for (int x = 0; x < 400; ++x) im.at(x, y) = uint16_t(std::lround(60 * std::exp(-0.5 * std::pow((x - x_of(y)) / 1.1, 2))));
  for (int y = 3; y < 120; y += 7) im.at(300 + (y * 37) % 80, y) = 200;
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 1.0; p.threshold = 30; p.keep_doubtful = true;
  const Peaks before = find_peaks(im, nullptr, p, LineAxis::Rows);
  EXPECT_GT(before.pos[31], 290);
  p.line_support = 2;
  const Peaks pk = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (int y = 0; y < 120; ++y) {
    if (y < 20 || y >= 100) { EXPECT_TRUE(std::isnan(pk.pos[size_t(y)])) << y; EXPECT_EQ(pk.reason[size_t(y)], Reason::NoLaser) << y; }
    else if (y >= 23 && y < 97) { EXPECT_NEAR(pk.pos[size_t(y)], x_of(y), 0.1) << y; EXPECT_EQ(pk.reason[size_t(y)], Reason::Ok) << y; }
  }
}

TEST(Peaks, ALineWithAStepKeepsBothParts) {
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 1.0;
  Image16 im(200, 60);
  for (int y = 0; y < 60; ++y) for (int x = 0; x < 200; ++x) im.at(x, y) = uint16_t(std::lround(400 * std::exp(-0.5 * std::pow((x - (y < 30 ? 50.3 : 90.3)) / 1.1, 2))));
  p.line_support = 2;
  const Peaks pk = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (int y = 0; y < 60; ++y) EXPECT_NEAR(pk.pos[size_t(y)], y < 30 ? 50.3 : 90.3, 0.6) << y;
}

// A line with the laser's grain: every pixel's brightness is off by about 30 %. x_of: where the line truly is.
template <class F> Image16 grainy_line(F x_of, int rows) {
  std::mt19937 rng(7);
  std::gamma_distribution<double> grain(11, 1 / 11.0);
  Image16 im(200, rows);
  for (int y = 0; y < rows; ++y) for (int x = 0; x < 200; ++x) im.at(x, y) = uint16_t(std::lround(400 * grain(rng) * std::exp(-0.5 * std::pow((x - x_of(y)) / 1.3, 2))));
  return im;
}
template <class F> double line_error(const Peaks& pk, F x_of, int from, int to) {
  double s = 0;
  for (int y = from; y < to; ++y) s += std::pow(pk.pos[size_t(y)] - x_of(y), 2);
  return std::sqrt(s / (to - from));
}

TEST(Peaks, LinePiecesTakeOutTheGrainAndKeepStepsAndCorners) {
  PeakParams today, row, pieces;
  for (PeakParams* p : {&today, &row, &pieces}) { p->method = PeakMethod::Steger; p->steger_sigma = 1.5; p->line_support = 2; p->keep_doubtful = true; }
  today.steger_along = 1.2; row.steger_along = 0; pieces.steger_along = 1.2; pieces.line_pieces = 3;
  auto slant = [](int y) { return 60.3 + 0.3 * y; };
  const Image16 a = grainy_line(slant, 200);
  const double alone = line_error(find_peaks(a, nullptr, row, LineAxis::Rows), slant, 10, 190);
  EXPECT_LT(line_error(find_peaks(a, nullptr, pieces, LineAxis::Rows), slant, 10, 190), 0.65 * alone);
  auto step = [](int y) { return (y / 20) % 2 ? 63.3 : 60.3; };
  auto corner = [](int y) { return 60.3 + std::abs(y % 40 - 20); };
  for (const auto& im_of : {std::function<double(int)>(step), std::function<double(int)>(corner)}) {
    const Image16 im = grainy_line(im_of, 200);
    const double now = line_error(find_peaks(im, nullptr, today, LineAxis::Rows), im_of, 10, 190);
    EXPECT_LT(line_error(find_peaks(im, nullptr, pieces, LineAxis::Rows), im_of, 10, 190), 0.75 * now);
  }
}

TEST(Peaks, LinePiecesLeaveACleanLineAndItsGapsAlone) {
  PeakParams p;
  p.method = PeakMethod::Steger; p.steger_sigma = 1.5; p.line_pieces = 3;
  Image16 im(200, 60);
  auto lit = [](int y) { return y >= 5 && y < 55 && !(y >= 25 && y < 32); };
  for (int y = 0; y < 60; ++y) for (int x = 0; lit(y) && x < 200; ++x) im.at(x, y) = uint16_t(std::lround(400 * std::exp(-0.5 * std::pow((x - 60.3 - 0.4 * y) / 1.3, 2))));
  const Peaks pk = find_peaks(im, nullptr, p, LineAxis::Rows);
  for (int y = 0; y < 60; ++y) {
    if (lit(y)) EXPECT_NEAR(pk.pos[size_t(y)], 60.3 + 0.4 * y, 0.05) << y;
    else EXPECT_TRUE(std::isnan(pk.pos[size_t(y)])) << y;
  }
}
