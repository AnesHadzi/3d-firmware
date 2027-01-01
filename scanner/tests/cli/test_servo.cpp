#include <gtest/gtest.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
#include <vector>
#include "cli/servo.hpp"
#include "io/servo.hpp"
using namespace scanner;
TEST(Servo, AngleMapsLinearlyToThePulse) {
  IoConfig io;   // 600..2400 us over 180 deg
  EXPECT_DOUBLE_EQ(servo_pulse_us(io, 0), 600.0);
  EXPECT_DOUBLE_EQ(servo_pulse_us(io, 90), 1500.0);
  EXPECT_DOUBLE_EQ(servo_pulse_us(io, 180), 2400.0);
}
TEST(Servo, AngleOutsideTheRangeIsRefused) {
  IoConfig io;
  EXPECT_THROW(servo_pulse_us(io, -1), std::invalid_argument);
  EXPECT_THROW(servo_pulse_us(io, 181), std::invalid_argument);
}
TEST(Servo, SweepIsATriangleAroundTheCenter) {
  IoConfig io;   // 30 +- 10 deg, 4 s
  EXPECT_NEAR(servo_sweep_angle(io, 0, 30), 30, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 1, 30), 40, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 2, 30), 30, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 3, 30), 20, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 4, 30), 30, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 5, 30), 40, 1e-9);
  for (double t = 0; t < 12; t += 0.07) {
    const double a = servo_sweep_angle(io, t, 30);
    EXPECT_GE(a, 20 - 1e-9); EXPECT_LE(a, 40 + 1e-9);
  }
}

// The probe: one cycle over the full range, from the center and back to it (30 +- 10 deg in 4 s = 10 deg/s).
TEST(Servo, ProbeStartsAndEndsAtTheCenter) {
  IoConfig io;
  EXPECT_NEAR(servo_probe_angle(io, 0), 30, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 1), 40, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 3), 20, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 4), 30, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 5), 30, 1e-9);
}
// The laser never jumps: an object off to one side is swept from the center and back to it, always at the sweep's speed.
TEST(Servo, AStationNeverJumps) {
  IoConfig io;
  for (const std::vector<double>& seen : {std::vector<double>{34, 38}, {21, 23}, {27, 29, 33}, {}}) {
    const IoConfig n = servo_narrowed(io, seen, 2.0);
    const double T = servo_scan_seconds(n);
    EXPECT_NEAR(servo_sweep_angle(n, 0, 30), 30, 1e-9);
    EXPECT_NEAR(servo_sweep_angle(n, T, 30), 30, 1e-9);
    double lo = 99, hi = 0, last = 30;
    for (double t = 0; t < T; t += 0.01) {
      const double a = servo_sweep_angle(n, t, 30);
      EXPECT_LE(std::abs(a - last), 0.1 + 1e-9);   // 10 deg/s
      last = a; lo = std::min(lo, a); hi = std::max(hi, a);
    }
    for (double s : seen) { EXPECT_LE(lo, s); EXPECT_GE(hi, s); }
  }
}
TEST(Servo, SweepNarrowsToTheObjectAtTheSameSpeed) {
  IoConfig io;
  const IoConfig n = servo_narrowed(io, {29, 27, 33}, 2.0);   // object seen from 27 to 33 deg -> 25..35
  EXPECT_NEAR(n.servo_center_deg, 30, 1e-9);
  EXPECT_NEAR(n.servo_sweep_amp_deg, 5, 1e-9);
  EXPECT_NEAR(n.servo_sweep_period_s, 2, 1e-9);   // half the range, half the time: 10 deg/s as before
}
TEST(Servo, NarrowedSweepStaysInsideTheFullRange) {
  IoConfig io;
  const IoConfig n = servo_narrowed(io, {21, 23}, 2.0);   // 19..25, the full range starts at 20
  EXPECT_NEAR(n.servo_center_deg - n.servo_sweep_amp_deg, 20, 1e-9);
  EXPECT_NEAR(n.servo_center_deg + n.servo_sweep_amp_deg, 30, 1e-9);   // and the center stays inside
  const IoConfig w = servo_narrowed(io, {20.5, 39.5}, 2.0);
  EXPECT_NEAR(w.servo_center_deg, 30, 1e-9);
  EXPECT_NEAR(w.servo_sweep_amp_deg, 10, 1e-9);
}
TEST(Servo, NothingSeenKeepsTheFullSweep) {
  IoConfig io;
  const IoConfig n = servo_narrowed(io, {}, 2.0);
  EXPECT_DOUBLE_EQ(n.servo_center_deg, io.servo_center_deg);
  EXPECT_DOUBLE_EQ(n.servo_sweep_amp_deg, io.servo_sweep_amp_deg);
  EXPECT_DOUBLE_EQ(n.servo_sweep_period_s, io.servo_sweep_period_s);
}

TEST(Servo, AScanLastsTheConfiguredNumberOfSweepCycles) {
  IoConfig io;   // 4 s per cycle, 3 cycles
  EXPECT_DOUBLE_EQ(servo_scan_seconds(io), 12);
  EXPECT_DOUBLE_EQ(servo_scan_seconds(servo_narrowed(io, {29, 27, 33}, 2.0)), 6);   // half the range
}

// A servo that is already pulsing (it holds after a scan): a new frequency takes effect on the next move.
TEST(Servo, ARunningChannelTakesTheConfiguredFrequency) {
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() / ("servo_pwm_" + std::to_string(::getpid()));
  fs::remove_all(root);
  const fs::path ch = root / "pwmchip0" / "pwm0";
  fs::create_directories(ch);
  fs::create_directories(root / "1f00098000.pwm");
  fs::create_directory_symlink(root / "1f00098000.pwm", root / "pwmchip0" / "device");
  auto set = [&](const char* name, const char* v) { std::ofstream(ch / name) << v; };
  auto get = [&](const char* name) { std::ifstream in(ch / name); std::string v; in >> v; return v; };
  set("enable", "1"); set("period", "20000000"); set("duty_cycle", "900000");
  IoConfig io;
  io.pwm_sysfs = root.string();
  io.servo_pwm_hz = 200;
  Servo(io).set_angle(90);
  EXPECT_EQ(get("period"), "5000000");
  EXPECT_EQ(get("duty_cycle"), "1500000");
  EXPECT_EQ(get("enable"), "1");
  // The next scan glides from where the servo holds instead of jumping: 10 deg at 20 deg/s.
  const auto t0 = std::chrono::steady_clock::now();
  Servo(io).glide_to(80);
  EXPECT_GE(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), 0.4);
  EXPECT_EQ(get("duty_cycle"), "1400000");
  fs::remove_all(root);
}

// At a slow sweep one picture asks for less than 1 us more (0.066 deg = 0.66 us). Every such step must reach the servo: when small
// ones were held back, the laser rested for a picture and then jumped twice as far.
TEST(Servo, EverySmallStepOfASlowSweepReachesTheServo) {
  namespace fs = std::filesystem;
  const fs::path root = fs::temp_directory_path() / ("servo_small_" + std::to_string(::getpid()));
  fs::remove_all(root);
  const fs::path ch = root / "pwmchip0" / "pwm0";
  fs::create_directories(ch);
  fs::create_directories(root / "1f00098000.pwm");
  fs::create_directory_symlink(root / "1f00098000.pwm", root / "pwmchip0" / "device");
  auto set = [&](const char* name, const char* v) { std::ofstream(ch / name) << v; };
  auto duty = [&] { std::ifstream in(ch / "duty_cycle"); long v = 0; in >> v; return v; };
  set("enable", "1"); set("period", "6666667"); set("duty_cycle", "1200000");
  IoConfig io;
  io.pwm_sysfs = root.string();
  io.servo_pwm_hz = 150;
  Servo servo(io);
  servo.set_angle(60);
  long last = duty();
  EXPECT_EQ(last, 1200000);
  for (int i = 1; i <= 30; ++i) {
    servo.set_angle(60 + 0.066 * i);
    EXPECT_NEAR(duty() - last, 660, 1) << "step " << i;
    last = duty();
  }
  fs::remove_all(root);
}
