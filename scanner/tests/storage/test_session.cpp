#include <gtest/gtest.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include "common/config.hpp"
#include "common/errors.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
using namespace scanner;
namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/t6_sess_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
json load(const fs::path& f) { std::ifstream in(f); return json::parse(in); }
StereoPair pair_of(uint16_t v0, uint16_t v1, int64_t t0, int64_t t1) {
  StereoPair p;
  p.f0.cam = 0; p.f0.ts_ns = t0; p.f0.img = Image16(6, 4, v0);
  p.f1.cam = 1; p.f1.ts_ns = t1; p.f1.img = Image16(6, 4, v1);
  return p;
}
}  // namespace

TEST(Session, CreateWritesSessionJsonAndCurrent) {
  TmpDir d;
  Config cfg; cfg.capture.fps = 7;
  Session s = Session::create(d.p / "sessions", "calib01", cfg, "1.2.3");
  EXPECT_TRUE(fs::is_directory(s.dir()));
  EXPECT_EQ(s.dir().parent_path(), d.p / "sessions");
  const std::string name = s.dir().filename().string();
  EXPECT_EQ(name.size(), std::string("2026-12-07_1530_calib01").size()) << name;
  EXPECT_EQ(name.substr(name.size() - 8), "_calib01");
  json j = load(s.dir() / "session.json");
  EXPECT_EQ(j["name"], "calib01");
  EXPECT_EQ(j["software_version"], "1.2.3");
  EXPECT_TRUE(j.contains("created"));
  EXPECT_EQ(j["config"]["capture"]["fps"], 7);
  EXPECT_EQ(j["config"]["io"]["pwm_device_suffix"], "1f00098000.pwm");
  EXPECT_TRUE(j["config"]["peaks"]["sat_max_fwhm"].is_null());
  EXPECT_TRUE(fs::exists(d.p / "current_session"));
  EXPECT_EQ(Session::current(d.p / "sessions").dir(), s.dir());
  EXPECT_EQ(Session::current(d.p / "sessions/").dir(), s.dir());   // trailing slash
}

TEST(Session, SecondSessionSameMinuteGetsDistinctFolder) {
  TmpDir d;
  Session a = Session::create(d.p / "s", "x", Config{}, "v");
  Session b = Session::create(d.p / "s", "x", Config{}, "v");
  EXPECT_NE(a.dir(), b.dir());
  EXPECT_EQ(Session::current(d.p / "s").dir(), b.dir());
}

TEST(Session, ConfigSnapshotLoadsBack) {
  TmpDir d;
  Config cfg; cfg.capture.exposure_us = 1234; cfg.profile.line_axis = LineAxis::Rows; cfg.peaks.method = PeakMethod::Gauss3;
  Session s = Session::create(d.p / "s", "x", cfg, "v");
  std::ofstream(d.p / "cfg.json") << load(s.dir() / "session.json")["config"].dump(2);
  Config back = load_config(d.p / "cfg.json");
  EXPECT_EQ(back.capture.exposure_us, 1234);
  EXPECT_EQ(back.profile.line_axis, LineAxis::Rows);
  EXPECT_EQ(back.peaks.method, PeakMethod::Gauss3);
}

TEST(Session, InvalidNameThrows) {
  TmpDir d;
  EXPECT_THROW(Session::create(d.p / "s", "", Config{}, "v"), CaptureError);
  EXPECT_THROW(Session::create(d.p / "s", "a/b", Config{}, "v"), CaptureError);
}

TEST(Session, SavePairNamesAndContents) {
  TmpDir d;
  Session s = Session::create(d.p / "s", "x", Config{}, "v");
  PairMeta m; m.type = FrameType::Calib; m.step = -1; m.index = 0; m.exposure_us = 2000; m.gain = 1.5; m.fps = 10;
  fs::path f1 = s.save_pair(pair_of(5, 1023, 1'000'000, 1'020'500), m);
  EXPECT_EQ(f1, s.dir() / "0001_calib_0");
  for (auto n : {"cam0.png", "cam1.png", "pair.json"}) EXPECT_TRUE(fs::exists(f1 / n)) << n;
  json j = load(f1 / "pair.json");
  EXPECT_EQ(j["type"], "calib");
  EXPECT_EQ(j["step"], -1);
  EXPECT_EQ(j["index"], 0);
  EXPECT_DOUBLE_EQ(j["dt_us"].get<double>(), 20.5);
  EXPECT_EQ(j["t_cam0_ns"], 1'000'000);
  EXPECT_EQ(j["t_cam1_ns"], 1'020'500);
  EXPECT_EQ(j["exposure_us"], 2000);
  EXPECT_EQ(j["gain"], 1.5);
  EXPECT_EQ(j["fps"], 10);
  EXPECT_EQ(read_png16(f1 / "cam1.png").at(2, 3), 1023);

  PairMeta m2; m2.type = FrameType::LaserOn; m2.step = 3; m2.index = 1;
  fs::path f2 = s.save_pair(pair_of(0, 0, 0, 0), m2);
  EXPECT_EQ(f2, s.dir() / "0002_laser_on_step003_1");
  EXPECT_EQ(load(f2 / "pair.json")["step"], 3);
  EXPECT_EQ(load(f2 / "pair.json")["type"], "laser_on");
  // Numbering continues after reopening the session.
  Session again = Session::open(s.dir());
  EXPECT_EQ(again.save_pair(pair_of(0, 0, 0, 0), m), s.dir() / "0003_calib_0");
}

TEST(Session, FrameTypeNames) {
  EXPECT_STREQ(to_string(FrameType::Calib), "calib");
  EXPECT_STREQ(to_string(FrameType::LaserOn), "laser_on");
  EXPECT_STREQ(to_string(FrameType::LaserOff), "laser_off");
  EXPECT_STREQ(to_string(FrameType::Marker), "marker");
  EXPECT_STREQ(to_string(FrameType::Snapshot), "snapshot");
}

TEST(Session, Png16RoundTrip) {
  TmpDir d;
  Image16 img(37, 11);
  for (int y = 0; y < img.height; ++y)
    for (int x = 0; x < img.width; ++x) img.at(x, y) = uint16_t((x * 31 + y * 97) % 1024);
  img.at(0, 0) = 1023; img.at(36, 10) = 0;
  write_png16(d.p / "a.png", img);
  Image16 back = read_png16(d.p / "a.png");
  EXPECT_EQ(back.width, 37); EXPECT_EQ(back.height, 11);
  EXPECT_EQ(back.data, img.data);
  EXPECT_EQ(back.at(0, 0), 1023);
}

TEST(Session, ReadMissingPngThrows) {
  EXPECT_THROW(read_png16("/nonexistent/x.png"), CaptureError);
}

TEST(Session, CurrentWithoutSessionThrows) {
  TmpDir d;
  EXPECT_THROW(Session::current(d.p / "sessions"), CaptureError);
  std::ofstream(d.p / "current_session") << (d.p / "gone").string() << "\n";
  EXPECT_THROW(Session::current(d.p / "sessions"), CaptureError);
}

TEST(Session, FreeSpaceIsPositive) {
  TmpDir d;
  EXPECT_GT(free_space_gb(d.p), 0.0);
  EXPECT_GT(free_space_gb(d.p / "not" / "yet"), 0.0);
}

TEST(Session, SelectWritesCurrentFile) {
  TmpDir d;
  Session a = Session::create(d.p / "sessions", "a", Config{}, "v");
  Session b = Session::create(d.p / "sessions", "b", Config{}, "v");
  EXPECT_EQ(Session::current(d.p / "sessions").dir(), b.dir());
  Session::select(d.p / "sessions", a.dir());
  EXPECT_EQ(Session::current(d.p / "sessions").dir(), a.dir());
  EXPECT_EQ(Session::current_file(d.p / "sessions/"), d.p / "current_session");
  EXPECT_THROW(Session::select(d.p / "sessions", d.p / "sessions/none"), CaptureError);
}

TEST(Session, WritesAStereoPairAsTwoPngsInANewFolder) {
  const std::filesystem::path dir = std::filesystem::temp_directory_path() / "scanner_pair_test" / "dot_images";
  std::filesystem::remove_all(dir.parent_path());
  StereoPair p;
  p.f0.img.width = p.f1.img.width = 4;
  p.f0.img.height = p.f1.img.height = 2;
  p.f0.img.data = {0, 1, 2, 3, 4, 5, 6, 1023};
  p.f1.img.data = {1023, 6, 5, 4, 3, 2, 1, 0};
  write_stereo_png16(dir, "station_03", p);
  EXPECT_EQ(read_png16(dir / "station_03_cam0.png").data, p.f0.img.data);
  EXPECT_EQ(read_png16(dir / "station_03_cam1.png").data, p.f1.img.data);
  std::filesystem::remove_all(dir.parent_path());
}
