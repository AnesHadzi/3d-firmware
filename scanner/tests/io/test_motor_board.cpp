#include <gtest/gtest.h>
#include "common/errors.hpp"
#include "io/motor_board.hpp"
#include "support/fake_board.hpp"
using namespace scanner;
using namespace std::chrono_literals;

TEST(MotorBoard, ReturnsTheTextAfterOk) {
  FakeBoard b([](const std::string&) { return "OK 30.000\r\n"; });
  MotorBoard m(b.path);
  EXPECT_EQ(m.command("MOVE 30", 2s), "30.000");
  EXPECT_NE(b.got().find("MOVE 30\n"), std::string::npos);
}
TEST(MotorBoard, ErrAndSilenceThrow) {
  FakeBoard err([](const std::string&) { return "ERR no answer from the TMC2209\r\n"; });
  EXPECT_THROW(MotorBoard(err.path).command("MOVE 30", 2s), HardwareError);
  FakeBoard mute([](const std::string&) { return std::string(); });
  EXPECT_THROW(MotorBoard(mute.path).command("PING", 200ms), HardwareError);
}
TEST(MotorBoard, MissingDeviceThrows) { EXPECT_THROW(MotorBoard("/dev/does-not-exist"), HardwareError); }
TEST(MotorBoard, SendDoesNotWaitForAReply) {
  FakeBoard b([](const std::string&) { return std::string(); });
  MotorBoard m(b.path);
  m.send("STOP");
  std::this_thread::sleep_for(100ms);
  EXPECT_NE(b.got().find("STOP\n"), std::string::npos);
}
TEST(MotorBoard, AScanTurnsTheDiscSlowly) {
  // A light object crept on the disc at the board's full 90 deg/s (run1-0278: 3.7 deg over one scan).
  EXPECT_EQ(scan_move_command(30), "MOVE 30.000000 20.000000");
  EXPECT_EQ(scan_move_command(-117.5), "MOVE -117.500000 20.000000");
}

TEST(MotorBoard, ACommandReadsItsOwnReplyNotOneLeftByAStoppedMove) {
  // The turntable calibration sends MOVE and STOP without reading; the board answers "ERR stopped" for the move and "OK" for OFF.
  FakeBoard b([](const std::string& line) {
    if (line == "STOP") return std::string("ERR stopped\r\n");
    if (line == "OFF") return std::string("OK\r\n");
    return std::string("OK 90.000\r\n");
  });
  MotorBoard m(b.path);
  m.send("STOP");
  m.send("OFF");
  std::this_thread::sleep_for(200ms);
  EXPECT_EQ(m.command("MOVE 90", 2s), "90.000");
}
