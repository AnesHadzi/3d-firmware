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

TEST(Session, CreateWritesSessionJson) {
  TmpDir d;
  Config cfg; cfg.capture.fps = 7;
  const Session s = Session::create(d.p / "sessions/calib-1/", cfg, "1.2.3");
  EXPECT_EQ(s.dir(), d.p / "sessions/calib-1");
  const json j = load(s.dir() / "session.json");
  EXPECT_EQ(j["name"], "calib-1");
  EXPECT_EQ(j["software_version"], "1.2.3");
  EXPECT_EQ(j["created"].get<std::string>().size(), std::string("2026-12-07T15:30:00+0100").size());
  EXPECT_EQ(j["config"]["capture"]["fps"], 7);
  EXPECT_EQ(j["config"]["io"]["pwm_device_suffix"], "1f00098000.pwm");
  EXPECT_TRUE(j["config"]["peaks"]["sat_max_fwhm"].is_null());
  EXPECT_THROW(Session::create(d.p / "sessions/calib-1", cfg, "1.2.3"), CaptureError);   // never over an older one
}

TEST(Session, OpenNeedsASessionAndOpenOrCreateMakesOne) {
  TmpDir d;
  EXPECT_THROW(Session::open(d.p / "s"), CaptureError);
  Session s = Session::open_or_create(d.p / "s", Config{}, "v");
  s.save_pair(pair_of(1, 2, 0, 0), {});
  EXPECT_EQ(Session::open_or_create(d.p / "s", Config{}, "v").pairs().size(), 1u);
  EXPECT_EQ(Session::open(d.p / "s").pairs().size(), 1u);
}

TEST(Session, ConfigSnapshotLoadsBack) {
  TmpDir d;
  Config cfg; cfg.capture.exposure_us = 1234; cfg.profile.line_axis = LineAxis::Rows; cfg.peaks.method = PeakMethod::Gauss3;
  Session s = Session::create(d.p / "s", cfg, "v");
  std::ofstream(d.p / "cfg.json") << load(s.dir() / "session.json")["config"].dump(2);
  Config back = load_config(d.p / "cfg.json");
  EXPECT_EQ(back.capture.exposure_us, 1234);
  EXPECT_EQ(back.profile.line_axis, LineAxis::Rows);
  EXPECT_EQ(back.peaks.method, PeakMethod::Gauss3);
}

TEST(Session, SavePairNamesAndContents) {
  TmpDir d;
  Session s = Session::create(d.p / "s", Config{}, "v");
  EXPECT_TRUE(s.pairs().empty());
  const fs::path f1 = s.save_pair(pair_of(5, 1023, 1'000'000, 1'020'500), {2000, 1.5, 10});
  EXPECT_EQ(f1, s.dir() / "0001_calib_0");
  for (auto n : {"cam0.png", "cam1.png", "pair.json"}) EXPECT_TRUE(fs::exists(f1 / n)) << n;
  const json j = load(f1 / "pair.json");
  EXPECT_DOUBLE_EQ(j["dt_us"].get<double>(), 20.5);
  EXPECT_EQ(j["t_cam0_ns"], 1'000'000);
  EXPECT_EQ(j["t_cam1_ns"], 1'020'500);
  EXPECT_EQ(j["exposure_us"], 2000);
  EXPECT_EQ(j["gain"], 1.5);
  EXPECT_EQ(j["fps"], 10);
  EXPECT_EQ(read_png16(f1 / "cam1.png").at(2, 3), 1023);
  // Numbering continues after reopening, also when a pair in between was deleted.
  Session again = Session::open(s.dir());
  EXPECT_EQ(again.save_pair(pair_of(0, 0, 0, 0), {}), s.dir() / "0002_calib_0");
  fs::remove_all(f1);
  EXPECT_EQ(again.save_pair(pair_of(0, 0, 0, 0), {}), s.dir() / "0003_calib_0");
}

TEST(Session, PairsAreTheCalibrationPairsInOrder) {
  TmpDir d;
  const Session s = Session::create(d.p / "s", Config{}, "v");
  for (const char* n : {"0010_calib_0", "0002_calib_1", "0003_laser_on_step003_1", ".0005_calib_0.tmp", "profiles", "0006_bogus_0"}) fs::create_directories(s.dir() / n);
  std::ofstream(s.dir() / "0007_calib_0") << "";   // not a folder
  EXPECT_EQ(s.pairs(), (std::vector<fs::path>{s.dir() / "0002_calib_1", s.dir() / "0010_calib_0"}));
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

TEST(Session, FreeSpaceIsPositive) {
  TmpDir d;
  EXPECT_GT(free_space_gb(d.p), 0.0);
  EXPECT_GT(free_space_gb(d.p / "not" / "yet"), 0.0);
}

TEST(Session, APictureLeavesTheSpaceAScanNeeds) {
  const fs::path dir = fs::temp_directory_path() / ("scanner_space_" + std::to_string(::getpid()));
  StereoPair p;
  p.f0.img = Image16(4, 3); p.f1.img = Image16(4, 3);
  EXPECT_THROW(write_stereo_png16(dir, "a", p, 1e9), CaptureError);
  EXPECT_FALSE(fs::exists(dir));
  write_stereo_png16(dir, "a", p, 1e-6);
  EXPECT_TRUE(fs::exists(dir / "a_cam1.png"));
  fs::remove_all(dir);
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
