#include <gtest/gtest.h>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unistd.h>
#include "calib/calib_file.hpp"
#include "camera/fake_camera.hpp"
#include "capture/capture_controller.hpp"
#include "cli/pose_scan.hpp"
#include "cli/servo.hpp"
#include "geometry/ply.hpp"
#include "io/fake_pulse_source.hpp"
#include "turntable/calib_data.hpp"
namespace fs = std::filesystem;
using namespace scanner;
namespace {
std::string text(const fs::path& f) { std::ifstream in(f); std::ostringstream s; s << in.rdbuf(); return s.str(); }

// A scan of two stations of a flat object 10 mm above the disc, seen from straight above, 300 mm from the cameras. per_ms: brightness of
// the laser on it, counts per ms and gain. Cameras, trigger and servo are fakes, the rest is the scanner's own code.
struct TwoStations {
  LaserExposure light[2]; double pulses_us[2], gain[2];
  int starts[2];
  size_t points; std::string stats, out;
  explicit TwoStations(double per_ms, bool automatic = true) {
    char t[] = "/tmp/scan_exposure_XXXXXX";
    const fs::path dir = mkdtemp(t), chip = dir / "pwm" / "pwmchip0";
    fs::create_directories(chip / "pwm0");
    fs::create_directories(dir / "fake.pwm");
    fs::create_directory_symlink(dir / "fake.pwm", chip / "device");
    std::ofstream(chip / "pwm0" / "enable") << "1";
    Config cfg;
    cfg.io.pwm_sysfs = dir / "pwm"; cfg.io.pwm_device_suffix = "fake.pwm";
    cfg.io.servo_sweep_period_s = 0.8; cfg.io.servo_scan_cycles = 1; cfg.io.servo_probe_exposure_us = 10000;
    cfg.profile.line_radius_mm = 2.5;   // a picture row is 1 mm here
    cfg.capture.fps = 60; cfg.capture.exposure_us = 9000; cfg.capture.gain = 4; cfg.capture.min_free_gb = 0;
    cfg.capture.auto_exposure = automatic; cfg.capture.calib_dir = dir;
    std::ofstream(chip / "pwm0" / "period") << std::llround(1e9 / cfg.io.servo_pwm_hz);
    FakeCamera c0{0, "cam0"}, c1{1, "cam1"};
    FakePin laser, led;
    FakePulseSource pulses{c0, c1, laser, led};
    for (FakeCamera* c : {&c0, &c1})
      c->set_image_source([&, c, per_ms](int, bool on, bool) {
        Image16 im(200, 200);
        const double x0 = c == &c0 ? 110.3 : 80.3, peak = on ? per_ms * pulses.last_exposure_us() / 1000 * c->settings().gain : 0;   // 30 px apart: 300 mm
        for (int y = 0; y < 200; ++y) for (int x = 0; x < 200; ++x)
          im.at(x, y) = uint16_t(std::min(1023.0, 62 + peak * std::exp(-0.5 * std::pow((x - x0) / 1.2, 2))));
        return im;
      });
    CaptureController ctl(c0, c1, pulses, laser, led, cfg.capture);
    ctl.start_cameras();
    CalibFile calib;
    calib.model.cam0.K = calib.model.cam1.K = cv::Matx33d(300, 0, 100, 0, 300, 100, 0, 0, 1);
    calib.model.cam0.size = calib.model.cam1.size = {200, 200};
    calib.model.T = {-30, 0, 0};
    calib.turntable.emplace();
    calib.turntable->rig_from_axis = Rigid{cv::Matx33d(1, 0, 0, 0, -1, 0, 0, 0, -1), cv::Vec3d(0, 0, 310)};
    std::ofstream(dir / "pose.json") << R"({"ok":true,"rig_from_turntable":{"R":[1,0,0,0,-1,0,0,0,-1],"t":[0,0,310]}})";
    Servo servo(cfg.io);
    std::optional<LaserExposure> chosen;
    ScanArgs a;
    a.out_dir = dir / "scan"; a.pose_file = dir / "pose.json"; a.seconds = 1; a.exposure = &chosen;
    testing::internal::CaptureStdout();
    for (int k = 0; k < 2; ++k) {
      a.append = k > 0;
      const int before = pulses.starts();
      EXPECT_EQ(scan_pose(cfg, calib, ctl, &servo, a), kExitOk);
      light[k] = chosen.value_or(LaserExposure{}); pulses_us[k] = pulses.last_exposure_us(); gain[k] = c0.settings().gain; starts[k] = pulses.starts() - before;
      EXPECT_FALSE(laser.get());
    }
    out = testing::internal::GetCapturedStdout();
    stats = text(dir / "scan" / "scan.json");
    points = read_ply(dir / "scan" / "scan.ply").size();
    std::error_code ec;
    fs::remove_all(dir, ec);
  }
};
}

TEST(ScanExposure, BlackIsScannedWithTheMostLight) {
  const TwoStations s(10);
  EXPECT_DOUBLE_EQ(s.light[0].exposure_us, 11500);
  EXPECT_NEAR(s.light[0].gain, 4, 0.01);
  for (int k = 0; k < 2; ++k) { EXPECT_DOUBLE_EQ(s.pulses_us[k], 11500) << k; EXPECT_NEAR(s.gain[k], s.light[0].gain, 1e-9) << k; }
  EXPECT_GT(s.starts[0], s.starts[1]);   // chosen once
  EXPECT_GT(s.points, 5000u);
  EXPECT_NE(s.stats.find("\"exposure_us\": 11500"), std::string::npos) << s.stats;
  EXPECT_EQ(s.out.find("NOTE"), std::string::npos) << s.out;
}
TEST(ScanExposure, WhiteIsNotOverexposed) {
  const TwoStations s(130);   // clips in the bright part of the first pass
  EXPECT_NEAR(s.light[0].exposure_us, 5400, 300);
  EXPECT_DOUBLE_EQ(s.light[0].gain, 1);
  EXPECT_DOUBLE_EQ(s.pulses_us[1], s.light[0].exposure_us);
  EXPECT_DOUBLE_EQ(s.gain[1], 1);
  EXPECT_GT(s.points, 5000u);
  EXPECT_EQ(s.out.find("NOTE"), std::string::npos) << s.out;
}
TEST(ScanExposure, NothingSeenKeepsTheSettings) {
  const TwoStations none(0);
  EXPECT_DOUBLE_EQ(none.pulses_us[1], 9000);
  EXPECT_DOUBLE_EQ(none.gain[1], 4);
  EXPECT_NE(none.out.find("saw too little of the object"), std::string::npos);
}
TEST(ScanExposure, SwitchedOffKeepsTheSettings) {
  const TwoStations off(10, false);
  EXPECT_DOUBLE_EQ(off.pulses_us[0], 9000);
  EXPECT_DOUBLE_EQ(off.gain[0], 4);
  EXPECT_EQ(off.starts[0], off.starts[1]);
  EXPECT_GT(off.points, 5000u) << off.stats;
}
