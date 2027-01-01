#include <gtest/gtest.h>
#include <filesystem>
#include <unistd.h>
#include "calib/calib_file.hpp"
#include "camera/fake_camera.hpp"
#include "capture/capture_controller.hpp"
#include "cli/pose_scan.hpp"
#include "io/fake_pulse_source.hpp"
namespace fs = std::filesystem;
using namespace scanner;

// The point limit in one station: the rest of a full scan would record next to nothing, so the scan has to end and say why.
// A scan that runs until Stop simply ends there.
TEST(ScanLimit, EndsAFullScanButNotAsAnErrorWithoutStations) {
  char t[] = "/tmp/scan_limit_XXXXXX";
  const fs::path dir = mkdtemp(t);
  Config cfg;
  cfg.capture.fps = 50; cfg.capture.exposure_us = 2000; cfg.capture.min_free_gb = 0;
  FakeCamera c0{0, "cam0"}, c1{1, "cam1"};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  CaptureController ctl(c0, c1, pulses, laser, led, cfg.capture);
  ctl.start_cameras();
  CalibFile calib;
  calib.model.cam0.K = calib.model.cam1.K = cv::Matx33d(20, 0, 8, 0, 20, 4, 0, 0, 1);
  calib.model.cam0.size = calib.model.cam1.size = {16, 8};   // the fake camera's pictures
  calib.model.T = {-10, 0, 0};
  ScanArgs a;
  a.out_dir = dir;
  a.max_points = 0;
  a.seconds = 20;   // a station of the full scan
  testing::internal::CaptureStderr();
  EXPECT_EQ(scan_pose(cfg, calib, ctl, nullptr, a), kExitFail);
  EXPECT_NE(testing::internal::GetCapturedStderr().find("scanner: scan: the limit of 0 points is reached"), std::string::npos);
  a.seconds = 0;   // until Stop
  EXPECT_EQ(scan_pose(cfg, calib, ctl, nullptr, a), kExitOk);
  std::error_code ec;
  fs::remove_all(dir, ec);
}

// capture.save_lines: a station whose lines cannot be saved (here: pictures too small for a strip) is still scanned.
TEST(ScanLines, AScanGoesOnWhenTheLinesCannotBeSaved) {
  char t[] = "/tmp/scan_lines_XXXXXX";
  const fs::path dir = mkdtemp(t);
  Config cfg;
  cfg.capture.fps = 50; cfg.capture.exposure_us = 2000; cfg.capture.min_free_gb = 0; cfg.capture.save_lines = true;
  cfg.capture.lines_dir = (dir / "lines").string();
  FakeCamera c0{0, "cam0"}, c1{1, "cam1"};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  CaptureController ctl(c0, c1, pulses, laser, led, cfg.capture);
  ctl.start_cameras();
  CalibFile calib;
  calib.model.cam0.K = calib.model.cam1.K = cv::Matx33d(20, 0, 8, 0, 20, 4, 0, 0, 1);
  calib.model.cam0.size = calib.model.cam1.size = {16, 8};
  calib.model.T = {-10, 0, 0};
  ScanArgs a;
  a.out_dir = dir;
  a.seconds = 0.3;
  testing::internal::CaptureStdout();
  EXPECT_EQ(scan_pose(cfg, calib, ctl, nullptr, a), kExitOk);
  EXPECT_TRUE(fs::is_symlink(dir / "laser_lines"));
  EXPECT_NE(testing::internal::GetCapturedStdout().find("the laser lines of this station are not saved"), std::string::npos);
  std::error_code ec;
  fs::remove_all(dir, ec);
}
