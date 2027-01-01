#include <gtest/gtest.h>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include "common/errors.hpp"
#include "storage/line_strips.hpp"
namespace fs = std::filesystem;
using namespace scanner;
namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/strips_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
// A slanted laser line on uneven room light, on the lines from..to only.
void picture(LineAxis axis, Image16& on, Image16& room, int from = 20, int to = 70, double height = 500) {
  const int w = axis == LineAxis::Rows ? 120 : 90, h = axis == LineAxis::Rows ? 90 : 120;
  on = Image16(w, h); room = Image16(w, h);
  for (int y = 0; y < h; ++y) for (int x = 0; x < w; ++x) {
    const int line = axis == LineAxis::Rows ? y : x, k = axis == LineAxis::Rows ? x : y;
    room.at(x, y) = uint16_t(60 + (x + y) % 7);
    const double d = k - (line < 55 ? 30.3 : 55.3) - 0.21 * line, d2 = k - 100;   // the laser jumps at an edge, and lines 25..30 have a second spot
    const double v = height * (std::exp(-d * d / 5) + (line >= 25 && line <= 30 ? 0.9 * std::exp(-d2 * d2 / 5) : 0.0));
    on.at(x, y) = uint16_t(std::min(1023.0, room.at(x, y) + (line >= from && line <= to ? std::round(v) : 0.0)));
  }
}
PeakParams params() { PeakParams p; p.method = PeakMethod::Steger; p.steger_sigma = 1.5; p.steger_along = 1.2; p.threshold = 30; p.keep_doubtful = true; return p; }
}  // namespace

class LineStrips : public testing::TestWithParam<LineAxis> {};
TEST_P(LineStrips, TheLineIsFoundAgainAtTheSamePlace) {
  TmpDir d;
  Image16 on, room;
  picture(GetParam(), on, room);
  const Peaks pk = find_peaks(on, &room, params(), GetParam());
  { LineStripWriter w(d.p / "laser_lines/a.bin", on.width, on.height, GetParam()); w.add(70000, 1, on, &room, pk, {}); EXPECT_EQ(w.bytes(), fs::file_size(d.p / "laser_lines/a.bin")); }
  const StripFile f = read_line_strips(d.p / "laser_lines/a.bin");
  EXPECT_EQ(f.width, on.width); EXPECT_EQ(f.height, on.height); EXPECT_EQ(f.axis, GetParam());
  ASSERT_EQ(f.blocks.size(), 1u);
  EXPECT_EQ(f.blocks[0].frame, 70000u); EXPECT_EQ(f.blocks[0].cam, 1);
  const Image16 again = strip_image(f, f.blocks[0], &room);
  const Peaks pk2 = find_peaks(again, &room, params(), GetParam());
  int ok = 0;
  for (size_t i = 0; i < pk.size(); ++i) {
    ASSERT_EQ(pk.reason[i], pk2.reason[i]) << i;
    if (std::isfinite(pk.pos[i])) { ++ok; EXPECT_NEAR(pk.pos[i], pk2.pos[i], 0.005) << i; }
  }
  EXPECT_GE(ok, 49);
  EXPECT_EQ(pk.reason[27], Reason::Split);
}
INSTANTIATE_TEST_SUITE_P(Axis, LineStrips, testing::Values(LineAxis::Rows, LineAxis::Cols));

TEST(LineStripFile, SkippedLinesStayOutButNeighborsOfKeptOnesAreIn) {
  TmpDir d;
  Image16 on, room;
  picture(LineAxis::Rows, on, room);
  const Peaks pk = find_peaks(on, &room, params(), LineAxis::Rows);
  std::vector<uint8_t> skip(pk.size(), 0);
  for (size_t i = 40; i < skip.size(); ++i) skip[i] = 1;
  { LineStripWriter w(d.p / "a.bin", on.width, on.height, LineAxis::Rows); w.add(1, 0, on, &room, pk, skip); w.add(2, 0, on, &room, pk, std::vector<uint8_t>(pk.size(), 1)); }
  const StripFile f = read_line_strips(d.p / "a.bin");
  ASSERT_EQ(f.blocks.size(), 1u);   // nothing wanted: no block
  EXPECT_EQ(f.blocks[0].lines.front().line, 20 - kStripNear);
  EXPECT_EQ(f.blocks[0].lines.front().reason, Reason::NoLaser);
  EXPECT_EQ(f.blocks[0].lines.back().line, 39 + kStripNear);
}

TEST(LineStripFile, ClippedPixelsStayClippedAndACutFileKeepsItsWholeBlocks) {
  TmpDir d;
  Image16 on, room;
  picture(LineAxis::Rows, on, room, 20, 70, 3000);
  const Peaks pk = find_peaks(on, &room, params(), LineAxis::Rows);
  { LineStripWriter w(d.p / "a.bin", on.width, on.height, LineAxis::Rows); w.add(1, 0, on, &room, pk, {}); w.add(1, 1, on, &room, pk, {}); }
  const StripFile f = read_line_strips(d.p / "a.bin");
  ASSERT_EQ(f.blocks.size(), 2u);
  const Image16 img = strip_image(f, f.blocks[0], nullptr);
  EXPECT_EQ(img.at(45, 41), on.at(45, 41));   // the camera's own value
  EXPECT_EQ(img.at(5, 41), 0);
  EXPECT_EQ(img.at(39, 41), 1023);
  fs::resize_file(d.p / "a.bin", fs::file_size(d.p / "a.bin") - 1);
  EXPECT_EQ(read_line_strips(d.p / "a.bin").blocks.size(), 1u);
  std::ofstream(d.p / "b.bin") << "something else";
  EXPECT_THROW(read_line_strips(d.p / "b.bin"), CaptureError);
}

TEST(LineStripFile, NoiseIsLeftOut) {
  TmpDir d;
  Image16 on(120, 90, 60), room(120, 90, 60);
  for (int y = 10; y < 80; ++y) on.at(10 + (y * 41) % 100, y) = 200;   // one bright pixel per line, every time elsewhere
  const Peaks pk = find_peaks(on, &room, params(), LineAxis::Rows);
  ASSERT_NE(pk.reason[40], Reason::NoLaser);
  { LineStripWriter w(d.p / "a.bin", on.width, on.height, LineAxis::Rows); w.add(1, 0, on, &room, pk, {}); }
  EXPECT_TRUE(read_line_strips(d.p / "a.bin").blocks.empty());
}

TEST(LineStripFile, ANewScanReplacesOnlyTheStationFiles) {
  TmpDir d;
  fs::create_directories(d.p / "scan"); fs::create_directories(d.p / "lines");
  for (const char* n : {"station_000000.bin", "station_000650.bin", "notes.txt"}) std::ofstream(d.p / "lines" / n) << "x";
  start_line_strips(d.p / "scan", d.p / "lines");
  EXPECT_TRUE(fs::is_symlink(d.p / "scan/laser_lines"));
  EXPECT_TRUE(fs::exists(d.p / "scan/laser_lines/notes.txt"));
  EXPECT_FALSE(fs::exists(d.p / "lines/station_000000.bin"));
  std::ofstream(d.p / "lines/station_000000.bin") << "x";
  start_line_strips(d.p / "scan", "");   // a scan without lines: no link to the old ones, which stay
  EXPECT_FALSE(fs::exists(fs::symlink_status(d.p / "scan/laser_lines")));
  EXPECT_TRUE(fs::exists(d.p / "lines/station_000000.bin"));
}
