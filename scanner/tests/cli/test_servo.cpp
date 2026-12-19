#include <gtest/gtest.h>
#include <stdexcept>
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
