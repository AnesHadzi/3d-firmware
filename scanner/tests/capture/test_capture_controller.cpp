#include <gtest/gtest.h>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <string>
#include "camera/fake_camera.hpp"
#include "capture/capture_controller.hpp"
#include "common/errors.hpp"
#include "io/fake_pulse_source.hpp"
namespace fs = std::filesystem;
using namespace scanner;
using clk = std::chrono::steady_clock;
namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/t6_cap_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
CaptureConfig fast_cfg() {
  CaptureConfig c;
  c.fps = 50;                 // 20 ms period: 2n+5 periods = 220 ms for n = 3
  c.exposure_us = 2000;
  c.frame_timeout_ms = 400;
  c.frames_per_set = 3;
  c.min_free_gb = 0.0;
  return c;
}
// A complete fake rig.
struct Rig {
  FakeCamera c0{0, "cam0"}, c1{1, "cam1"};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  CaptureConfig cfg;
  CaptureController ctl;
  explicit Rig(CaptureConfig c = fast_cfg()) : cfg(c), ctl(c0, c1, pulses, laser, led, cfg) { ctl.start_cameras(); }
  void expect_all_off() {
    EXPECT_FALSE(laser.get());
    EXPECT_FALSE(led.get());
    EXPECT_FALSE(pulses.running());
  }
};
double seconds_since(clk::time_point t) { return std::chrono::duration<double>(clk::now() - t).count(); }
}  // namespace

TEST(CaptureController, StartCamerasPassesGain) {
  CaptureConfig c = fast_cfg(); c.gain = 3.5;
  Rig r(c);
  EXPECT_TRUE(r.c0.started());
  EXPECT_TRUE(r.c1.started());
  EXPECT_DOUBLE_EQ(r.c1.settings().gain, 3.5);
}

TEST(CaptureController, GrabCollectsPairsAndStopsPulses) {
  Rig r;
  auto res = r.ctl.grab(3);
  ASSERT_EQ(res.pairs.size(), 3u);
  EXPECT_FALSE(r.pulses.running());
  EXPECT_EQ(res.stats.pairs, 3);
  EXPECT_EQ(res.stats.max_abs_dt_ns, 20000);
  for (auto& p : res.pairs) { EXPECT_EQ(p.f0.cam, 0); EXPECT_EQ(p.f1.cam, 1); EXPECT_EQ(p.dt_ns(), 20000); }
  // A second grab starts clean (stale frames flushed).
  auto res2 = r.ctl.grab(2);
  ASSERT_EQ(res2.pairs.size(), 2u);
  EXPECT_GT(res2.pairs[0].f0.ts_ns, res.pairs[2].f0.ts_ns);
}

TEST(CaptureController, StopSetSavesBlocksInOrderWithPinStates) {
  TmpDir d;
  Rig r;
  Session s = Session::create(d.p / "sessions", "scan", Config{}, "test");
  auto folders = r.ctl.stop_set(s, 4, 2);
  ASSERT_EQ(folders.size(), 6u);
  const char* names[] = {"0001_laser_on_step004_0", "0002_laser_on_step004_1", "0003_laser_off_step004_0",
                         "0004_laser_off_step004_1", "0005_marker_step004_0", "0006_marker_step004_1"};
  const uint16_t expect_px[] = {1, 1, 0, 0, 2, 2};   // laser*1 + led*2 at the pulse
  for (size_t i = 0; i < 6; ++i) {
    EXPECT_EQ(folders[i], s.dir() / names[i]);
    EXPECT_EQ(read_png16(folders[i] / "cam0.png").at(0, 0), expect_px[i]) << names[i];
    EXPECT_EQ(read_png16(folders[i] / "cam1.png").at(0, 0), expect_px[i]) << names[i];
  }
  EXPECT_EQ(r.pulses.starts(), 3);
  r.expect_all_off();
}

TEST(CaptureController, StopSetDefaultCountFromConfig) {
  TmpDir d;
  CaptureConfig c = fast_cfg(); c.frames_per_set = 1;
  Rig r(c);
  Session s = Session::create(d.p / "s", "x", Config{}, "t");
  EXPECT_EQ(r.ctl.stop_set(s, 0).size(), 3u);
}

TEST(CaptureController, Cam1DroppingEvery3rdFrameNeverHangs) {
  Rig r;
  r.c1.set_drop_every(3);
  const auto t0 = clk::now();
  try {
    auto res = r.ctl.grab(3);
    EXPECT_EQ(res.pairs.size(), 3u);
    EXPECT_GE(res.stats.dropped0, 1);
  } catch (const CaptureError& e) {
    SUCCEED() << e.what();
  }
  // 2n+5 = 11 periods = 220 ms (+ first-frame slack); generous bound for a loaded machine.
  EXPECT_LT(seconds_since(t0), 1.5);
  EXPECT_FALSE(r.pulses.running());
}

TEST(CaptureController, UnpairableTimestampsFailAfter2nPlus5Periods) {
  Rig r;
  r.pulses.skew_ns = 5'000'000;   // 5 ms > 1 ms tolerance: nothing pairs
  const auto t0 = clk::now();
  try {
    r.ctl.grab(3);
    FAIL() << "expected CaptureError";
  } catch (const CaptureError& e) {
    std::string msg = e.what();
    EXPECT_NE(msg.find("0 of 3 pairs"), std::string::npos) << msg;
    EXPECT_NE(msg.find("11 pulse periods"), std::string::npos) << msg;
  }
  const double dt = seconds_since(t0);
  EXPECT_GE(dt, 0.2);    // ~ 11 * 20 ms
  EXPECT_LT(dt, 1.5);
  EXPECT_FALSE(r.pulses.running());
}

TEST(CaptureController, DeadCam1NamesCam1) {
  Rig r;
  r.c1.set_dead(true);
  const auto t0 = clk::now();
  try {
    r.ctl.grab(3);
    FAIL() << "expected CaptureError";
  } catch (const CaptureError& e) {
    std::string msg = e.what();
    EXPECT_NE(msg.find("no frames from cam1"), std::string::npos) << msg;
    EXPECT_EQ(msg.find("cam0 and"), std::string::npos) << msg;
    EXPECT_NE(msg.find("trigger"), std::string::npos) << msg;
  }
  EXPECT_LT(seconds_since(t0), 1.5);
  EXPECT_FALSE(r.pulses.running());
}

TEST(CaptureController, CameraThrowsMidStopSetLeavesAllOff) {
  TmpDir d;
  Rig r;
  Session s = Session::create(d.p / "s", "x", Config{}, "t");
  r.c0.set_throw_after(3);   // fails during the laser-off block
  EXPECT_THROW(r.ctl.stop_set(s, 1, 2), HardwareError);
  r.expect_all_off();
  // The rig is usable again afterwards.
  r.c0.set_throw_after(-1);
  EXPECT_EQ(r.ctl.grab(1).pairs.size(), 1u);
  r.expect_all_off();
}

TEST(CaptureController, CalibPairRefusedWhenDiskFull) {
  TmpDir d;
  CaptureConfig c = fast_cfg(); c.min_free_gb = 1e9;
  Rig r(c);
  Session s = Session::create(d.p / "s", "x", Config{}, "t");
  EXPECT_THROW(r.ctl.calib_pair(s), CaptureError);
  EXPECT_EQ(r.pulses.pulses(), 0);
  EXPECT_THROW(r.ctl.stop_set(s, 0, 1), CaptureError);
  EXPECT_EQ(r.pulses.pulses(), 0);
}

TEST(CaptureController, CalibPairSavesOnePairWithLedFromConfig) {
  TmpDir d;
  CaptureConfig c = fast_cfg(); c.led_for_calib = true;
  Rig r(c);
  Session s = Session::create(d.p / "s", "x", Config{}, "t");
  fs::path f = r.ctl.calib_pair(s);
  EXPECT_EQ(f, s.dir() / "0001_calib_0");
  EXPECT_EQ(read_png16(f / "cam0.png").at(0, 0), 2);   // LED on, laser off
  r.expect_all_off();
}

TEST(CaptureController, CalibPairUsesCalibExposureOthersUseScanExposure) {
  TmpDir d;
  CaptureConfig c = fast_cfg(); c.calib_exposure_us = 9000;
  Rig r(c);
  Session s = Session::create(d.p / "s", "x", Config{}, "t");
  r.ctl.calib_pair(s);
  EXPECT_EQ(r.pulses.last_exposure_us(), 9000);
  r.ctl.snapshot(false, false);
  EXPECT_EQ(r.pulses.last_exposure_us(), 2000);
}

TEST(EffectiveFps, KeepsTheConfiguredRateWhenTheExposureFits) {
  EXPECT_DOUBLE_EQ(effective_fps(60, 10000), 60);    // 10 ms + 5 ms margin = 15 ms < 16.7 ms
  EXPECT_DOUBLE_EQ(effective_fps(50, 2000), 50);
  EXPECT_DOUBLE_EQ(effective_fps(60, 0), 60);        // no exposure given: nothing to compare
}

TEST(EffectiveFps, LowersTheRateWhenItDoesNot) {
  EXPECT_NEAR(effective_fps(60, 14000), 1e6 / 19000, 1e-9);   // the exposure that left camera 1 blank at 60 fps
  EXPECT_NEAR(effective_fps(60, 30000), 1e6 / 35000, 1e-9);
  EXPECT_NEAR(effective_fps(60, 18000), 1e6 / 23000, 1e-9);
  EXPECT_NEAR(effective_fps(10, 30000), 10, 1e-9);            // already slow enough
}

TEST(CaptureController, LongExposureLowersTheTriggerRate) {
  CaptureConfig c = fast_cfg(); c.fps = 50; c.calib_exposure_us = 30000;   // 30 ms + 5 ms: at most 28.6 fps, the period is 20 ms
  Rig r(c);
  r.ctl.grab(1, 30000);
  EXPECT_NEAR(r.pulses.last_fps(), 1e6 / 35000, 1e-9);
  r.ctl.grab(1);                                  // the scan exposure (2 ms) fits again: the configured rate
  EXPECT_NEAR(r.pulses.last_fps(), 50, 1e-9);
  r.expect_all_off();
}

TEST(CaptureController, SnapshotSetsPinsThenAllOff) {
  Rig r;
  StereoPair p = r.ctl.snapshot(true, true);
  EXPECT_EQ(p.f0.img.at(0, 0), 3);
  EXPECT_EQ(p.f1.img.at(0, 0), 3);
  r.expect_all_off();
}

TEST(CaptureController, DestructorSwitchesAllOff) {
  FakeCamera c0{0}, c1{1};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  {
    CaptureController ctl(c0, c1, pulses, laser, led, fast_cfg());
    laser.set(true); led.set(true); pulses.start(50, 1000);
  }
  EXPECT_FALSE(laser.get());
  EXPECT_FALSE(led.get());
  EXPECT_FALSE(pulses.running());
}

TEST(CaptureFakes, PulseSourceTimestampsAndSkew) {
  FakeCamera c0{0}, c1{1};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  c0.start({}); c1.start({});
  pulses.skew_ns = 7;
  pulses.start(100, 1000);
  auto a = c0.wait_frame(std::chrono::milliseconds(500));
  auto b = c0.wait_frame(std::chrono::milliseconds(500));
  auto a1 = c1.wait_frame(std::chrono::milliseconds(500));
  pulses.stop();
  ASSERT_TRUE(a && b && a1);
  EXPECT_EQ(a->ts_ns, 0);
  EXPECT_EQ(b->ts_ns, 10'000'000);
  EXPECT_EQ(a1->ts_ns, 7);
  EXPECT_EQ(a1->cam, 1);
  EXPECT_FALSE(pulses.running());
  EXPECT_GE(pulses.pulses(), 2);
  EXPECT_THROW(pulses.start(100, 9950), HardwareError);
}

TEST(CaptureFakes, CameraDropDeadThrowAndSource) {
  FakeCamera c{0};
  EXPECT_THROW(c.wait_frame(std::chrono::milliseconds(0)), HardwareError);   // not started
  c.start({});
  EXPECT_FALSE(c.wait_frame(std::chrono::milliseconds(1)));
  c.set_drop_every(2);
  for (int k = 0; k < 4; ++k) c.trigger(k, k, false, false);
  int n = 0; while (c.wait_frame(std::chrono::milliseconds(0))) ++n;
  EXPECT_EQ(n, 2);
  c.set_drop_every(0);
  c.set_image_source([](int pulse, bool, bool) { return Image16(2, 2, uint16_t(pulse)); });
  c.trigger(9, 0, false, false);
  EXPECT_EQ(c.wait_frame(std::chrono::milliseconds(0))->img.at(1, 1), 9);
  c.set_dead(true);
  c.trigger(1, 0, true, true);
  EXPECT_FALSE(c.wait_frame(std::chrono::milliseconds(0)));
  c.set_dead(false);
  c.set_throw_after(1);
  c.trigger(1, 0, true, true); c.trigger(2, 0, true, true);
  EXPECT_TRUE(c.wait_frame(std::chrono::milliseconds(0)));
  EXPECT_THROW(c.wait_frame(std::chrono::milliseconds(0)), HardwareError);
  c.flush();
  c.stop();
  EXPECT_FALSE(c.started());
}

TEST(CaptureController, StreamDeliversPairsUntilCallbackStops) {
  Rig r;
  int n = 0;
  int64_t last_ts = -1;
  const PairerStats st = r.ctl.stream([&](StereoPair&& p) {
    EXPECT_GT(p.f0.ts_ns, last_ts);
    last_ts = p.f0.ts_ns;
    return ++n < 5;
  });
  EXPECT_EQ(n, 5);
  EXPECT_GE(st.pairs, 5);
  r.expect_all_off();   // pulses stopped; laser and LED never touched (laser = false)
}

TEST(CaptureController, StreamWithLaserKeepsItOnUntilTheEnd) {
  Rig r;
  int n = 0;
  r.ctl.stream([&](StereoPair&&) {
    EXPECT_TRUE(r.laser.get());    // on for every pair
    EXPECT_FALSE(r.led.get());
    return ++n < 5;
  }, true);
  EXPECT_EQ(n, 5);
  r.expect_all_off();              // laser, LED and pulses off again
}

TEST(CaptureController, StreamWithLaserSwitchesOffWhenACameraStalls) {
  Rig r;
  r.c1.set_dead(true);
  EXPECT_THROW(r.ctl.stream([](StereoPair&&) { return true; }, true), CaptureError);
  r.expect_all_off();
}

TEST(CaptureController, StreamEndsWithShutdownOnAllOff) {
  Rig r;
  std::thread t([&] { std::this_thread::sleep_for(std::chrono::milliseconds(100)); r.ctl.all_off(); });
  int n = 0;
  EXPECT_THROW(r.ctl.stream([&](StereoPair&&) { ++n; return true; }), CaptureError);
  t.join();
  EXPECT_GT(n, 0);
  r.expect_all_off();
}

TEST(CaptureController, StreamReportsStalledCamera) {
  Rig r;
  r.c1.set_dead(true);
  try {
    r.ctl.stream([](StereoPair&&) { return true; });
    FAIL() << "expected CaptureError";
  } catch (const CaptureError& e) {
    EXPECT_NE(std::string(e.what()).find("cam"), std::string::npos);
  }
  r.expect_all_off();
}

// The probe hands the lit laser to the scan that follows it: no off and on again in between.
TEST(CaptureController, StreamCanLeaveTheLaserOnForTheNextStream) {
  Rig r;
  r.ctl.stream([](StereoPair&&) { return false; }, /*laser=*/true, 0, /*keep_laser=*/true);
  EXPECT_TRUE(r.laser.get());
  EXPECT_FALSE(r.pulses.running());
  r.ctl.stream([&](StereoPair&&) { EXPECT_TRUE(r.laser.get()); return false; }, /*laser=*/true);
  r.expect_all_off();
}

TEST(CaptureController, StreamThatFailsSwitchesTheLaserOffEvenWhenAskedToKeepIt) {
  Rig r;
  EXPECT_THROW(r.ctl.stream([](StereoPair&&) -> bool { throw CaptureError("boom"); }, /*laser=*/true, 0, /*keep_laser=*/true),
               CaptureError);
  r.expect_all_off();
}
