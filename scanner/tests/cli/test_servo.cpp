#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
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
  EXPECT_NEAR(servo_sweep_angle(io, 0), 30, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 1), 40, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 2), 30, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 3), 20, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 4), 30, 1e-9);
  EXPECT_NEAR(servo_sweep_angle(io, 5), 40, 1e-9);
  for (double t = 0; t < 12; t += 0.07) {
    const double a = servo_sweep_angle(io, t);
    EXPECT_GE(a, 20 - 1e-9); EXPECT_LE(a, 40 + 1e-9);
  }
}

// The probe: one pass over the full range, at the speed of the sweep (30 +- 10 deg in 4 s = 10 deg/s).
TEST(Servo, ProbeGoesOnceFromTheLowEndToTheHighEndAtSweepSpeed) {
  IoConfig io;
  EXPECT_NEAR(servo_probe_angle(io, 0), 20, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 1), 30, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 2), 40, 1e-9);
  EXPECT_NEAR(servo_probe_angle(io, 5), 40, 1e-9);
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
  EXPECT_NEAR(n.servo_center_deg + n.servo_sweep_amp_deg, 25, 1e-9);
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
  fs::remove_all(root);
}
