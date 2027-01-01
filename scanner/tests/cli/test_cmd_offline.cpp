#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include "../calib/calib_test_rig.hpp"
#include "calib/calib_checks.hpp"
#include "calib/calib_file.hpp"
#include "calib/synthetic.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hw_lock.hpp"
#include "common/errors.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
using namespace scanner;

namespace {
struct TmpDir {
  fs::path p;
  explicit TmpDir(const std::string& name)
      : p(fs::temp_directory_path() / ("scanner_cli_" + std::to_string(getpid()) + "_" + name)) {
    fs::remove_all(p);
    fs::create_directories(p);
  }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};

Config offline_config(const fs::path& root) {
  Config cfg;
  cfg.capture.sessions_dir = (root / "sessions").string();
  cfg.capture.calib_dir = (root / "calib").string();
  cfg.capture.min_free_gb = 0;
  return cfg;
}

StereoPair pair_of(Image16 a, Image16 b) {
  StereoPair p;
  p.f0.cam = 0; p.f0.img = std::move(a); p.f0.ts_ns = 1000;
  p.f1.cam = 1; p.f1.img = std::move(b); p.f1.ts_ns = 1010;
  return p;
}

nlohmann::json read_json(const fs::path& f) {
  std::ifstream in(f);
  nlohmann::json j;
  in >> j;
  return j;
}
}  // namespace

TEST(CliOffline, CalibrateWritesTheCalibration) {
  TmpDir t("calibrate");
  const Config cfg = offline_config(t.p);
  CalibFile old;   // an older calibration with a turntable: the new cameras' one starts without it
  old.model.cam0.size = old.model.cam1.size = {1456, 1088};
  old.turntable = TurntableCalib{};
  save_calib(calib_file(cfg), old);
  Session s = Session::create(fs::path(cfg.capture.sessions_dir) / "calib-1", cfg, "test");
  const calibtest::Rig rig = calibtest::make_rig(true);
  const double tilts[5] = {-40, -20, 0, 20, 40}, yaws[5] = {-20, -10, 0, 10, 20};
  auto to16 = [](const cv::Mat& m8) {   // 8-bit render -> 10-bit frame (x4), saved as 16-bit PNG
    Image16 img(m8.cols, m8.rows);
    for (int y = 0; y < m8.rows; ++y)
      for (int x = 0; x < m8.cols; ++x) img.at(x, y) = uint16_t(m8.at<uint8_t>(y, x) * 4);
    return img;
  };
  for (int k = 0; k < 14; ++k) {
    const cv::Vec3d c(35 * std::sin(1.7 * k), 45 * std::cos(1.1 * k), 30 + 35 * std::sin(0.9 * k + 0.5));
    const calibtest::BoardPose p = calibtest::board_pose(cfg.board, c, tilts[k % 5], yaws[(k / 5 + k) % 5]);
    cv::Vec3d r, tv;
    calibtest::board_in_cam(p, rig.w0, r, tv);
    Image16 a = to16(render_charuco(cfg.board, rig.model.cam0, r, tv, 1.0, 100 + k));
    calibtest::board_in_cam(p, rig.w1, r, tv);
    Image16 b = to16(render_charuco(cfg.board, rig.model.cam1, r, tv, 1.0, 200 + k));
    s.save_pair(pair_of(std::move(a), std::move(b)), {2000, 1, 10});
  }
  ASSERT_EQ(run_calibrate(cfg, s.dir()), kExitOk);
  const fs::path cf = calib_file(cfg);
  const CalibFile c = load_calib(cf);
  EXPECT_FALSE(c.turntable.has_value());
  const auto check = check_cameras(cfg.capture.calib_dir, c);   // it can be checked on its own pictures
  ASSERT_TRUE(check);
  EXPECT_TRUE(check->ok) << describe(*check);
  EXPECT_GE(check->pictures, 8);
  EXPECT_NEAR(check->now.size_pct, 0, 0.05);
  EXPECT_NEAR(c.baseline_mm, cv::norm(rig.model.T), 1.0);
  // Report and overlays in <calib_dir>/<timestamp>/, previous calib.json kept.
  int reports = 0, report_json = 0, overlays = 0, kept = 0;
  for (const auto& e : fs::recursive_directory_iterator(cfg.capture.calib_dir)) {
    const std::string n = e.path().filename().string();
    reports += n == "calib_report.txt";
    overlays += n.rfind("overlay_", 0) == 0;
    report_json += n == "calib_report.json";
    kept += n.rfind("calib_", 0) == 0 && e.path().extension() == ".json" && n != "calib_report.json";
  }
  EXPECT_EQ(reports, 1);
  EXPECT_EQ(report_json, 1);   // the same report for the web UI
  EXPECT_EQ(overlays, 28);
  EXPECT_EQ(kept, 1);
}

TEST(CliOffline, CalibrateWithTooFewPairsWritesReportAndReturns4) {
  TmpDir t("calibrate_few");
  const Config cfg = offline_config(t.p);
  Session s = Session::create(fs::path(cfg.capture.sessions_dir) / "calib-1", cfg, "test");
  const Image16 blank(1456, 1088, 100);
  for (int k = 0; k < 2; ++k) s.save_pair(pair_of(blank, blank), {2000, 1, 10});
  EXPECT_EQ(run_calibrate(cfg, s.dir()), kExitCalib);
  EXPECT_FALSE(fs::exists(calib_file(cfg)));
  int reports = 0;
  for (const auto& e : fs::recursive_directory_iterator(cfg.capture.calib_dir))
    reports += e.path().filename() == "calib_report.txt";
  EXPECT_EQ(reports, 1);
}

TEST(CliOffline, CameraIdsAreRecordedOnce) {
  TmpDir t("ids");
  const Session s = Session::create(t.p / "calib-1", Config{}, "test");
  record_camera_ids(s.dir(), "/base/axi/pcie@120000/rp1/i2c@88000/imx296@1a", "/base/axi/pcie@120000/rp1/i2c@80000/imx296@1a");
  record_camera_ids(s.dir(), "other0", "other1");   // differs: warns, keeps the first
  const auto j = read_json(s.dir() / "session.json");
  EXPECT_EQ(j["camera_ids"]["cam0"], "/base/axi/pcie@120000/rp1/i2c@88000/imx296@1a");
  EXPECT_EQ(j["name"], "calib-1");
}

TEST(CliOffline, HwLockIsExclusive) {
  TmpDir t("hwlock");
  const fs::path f = t.p / "hw.lock";
  {
    HwLock a(f);
    EXPECT_THROW(HwLock b(f), HwBusyError);
  }
  HwLock c(f);   // released with a
  EXPECT_THROW(HwLock d(t.p / "nodir" / "hw.lock"), HardwareError);
}

