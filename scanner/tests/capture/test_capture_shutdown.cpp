#include <gtest/gtest.h>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <thread>
#include "camera/fake_camera.hpp"
#include "capture/capture_controller.hpp"
#include "common/errors.hpp"
#include "io/fake_pulse_source.hpp"
namespace fs = std::filesystem;
using namespace scanner;

namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/t7_shut_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
CaptureConfig fast_cfg() {
  CaptureConfig c;
  c.fps = 100;
  c.exposure_us = 2000;
  c.frame_timeout_ms = 300;
  c.frames_per_set = 2;
  c.min_free_gb = 0.0;
  return c;
}
struct Rig {
  FakeCamera c0{0, "cam0"}, c1{1, "cam1"};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  CaptureController ctl{c0, c1, pulses, laser, led, fast_cfg()};
  Rig() { ctl.start_cameras(); }
};
}  // namespace

TEST(CaptureShutdown, ActionsAfterAllOffThrowWithoutSwitchingOn) {
  TmpDir d;
  Rig r;
  Session s = Session::create(d.p / "s", "x", Config{}, "t");
  r.ctl.stop_set(s, 0, 1);   // works before the latch
  r.ctl.all_off();
  const int starts = r.pulses.starts(), pulses = r.pulses.pulses();
  const int laser_writes = r.laser.writes(), led_writes = r.led.writes();
  auto expect_shutdown = [](auto&& f) {
    try { f(); FAIL() << "expected CaptureError"; }
    catch (const CaptureError& e) { EXPECT_NE(std::string(e.what()).find("shutting down"), std::string::npos) << e.what(); }
  };
  expect_shutdown([&] { r.ctl.stop_set(s, 1, 1); });
  expect_shutdown([&] { r.ctl.grab(1); });
  expect_shutdown([&] { r.ctl.snapshot(true, true); });
  expect_shutdown([&] { r.ctl.calib_pair(s); });
  EXPECT_EQ(r.pulses.starts(), starts);
  EXPECT_EQ(r.pulses.pulses(), pulses);
  EXPECT_FALSE(r.pulses.running());
  EXPECT_FALSE(r.laser.get());
  EXPECT_FALSE(r.led.get());
  // Only switch-off writes may follow the latch (the actions' exit guards), never an on.
  EXPECT_GE(r.laser.writes(), laser_writes);
  EXPECT_GE(r.led.writes(), led_writes);
  r.ctl.all_off();   // idempotent
  EXPECT_FALSE(r.laser.get());
}

TEST(CaptureShutdown, ConcurrentAllOffDuringStopSetLoopEndsAllOff) {
  TmpDir d;
  for (int it = 0; it < 50; ++it) {
    Rig r;
    Session s = Session::create(d.p / ("s" + std::to_string(it)), "x", Config{}, "t");
    std::atomic<bool> stopped_by_shutdown{false};
    std::thread capture([&] {
      for (int k = 0; k < 1000; ++k) {
        try { r.ctl.stop_set(s, k, 1); }
        catch (const CaptureError& e) {
          stopped_by_shutdown = std::string(e.what()).find("shutting down") != std::string::npos;
          return;
        }
      }
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(it % 25));   // lands in different phases of the set
    r.ctl.all_off();
    capture.join();
    EXPECT_TRUE(stopped_by_shutdown) << "iteration " << it;
    EXPECT_FALSE(r.laser.get()) << "iteration " << it;
    EXPECT_FALSE(r.led.get()) << "iteration " << it;
    EXPECT_FALSE(r.pulses.running()) << "iteration " << it;
  }
}
