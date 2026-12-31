#include <gtest/gtest.h>
#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <nlohmann/json.hpp>
#include "cli/commands.hpp"
#include "io/motor_board.hpp"
#include "support/fake_board.hpp"
using namespace scanner;

static std::string empty_calib_dir(const char* name) {
  const auto d = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(d);
  std::filesystem::create_directories(d);
  return d.string();
}

// The motor is off after the move; the gear ratio and the speed go with the command.
TEST(CmdTilt, SendsTheRatioAndReleasesTheMotor) {
  const auto fw = std::filesystem::temp_directory_path() / "cmd_tilt_main.py";
  std::ofstream(fw) << "VERSION = \"0.7\"\n";
  FakeBoard b([](const std::string& line) -> std::string { return line == "PING" ? "OK scanner-pico 0.7\r\n" : line == "TILTED" ? "OK 0.000\r\n" : "OK\r\n"; });
  Config cfg;
  cfg.capture.calib_dir = empty_calib_dir("cmd_tilt_calib");
  cfg.motor.device = b.path;
  cfg.motor.firmware = fw.string();
  EXPECT_DOUBLE_EQ(cfg.motor.tilt_ratio, 16);
  EXPECT_DOUBLE_EQ(cfg.motor.tilt_deg_per_s, 30);
  EXPECT_EQ(run_tilt(cfg, -5, 16, 15), kExitOk);
  const std::string g = b.got();
  EXPECT_NE(g.find("TILT -5.000000 16.000000 15.000000\n"), std::string::npos) << g;
  ASSERT_NE(g.find("OFF TILT\n"), std::string::npos) << g;
  EXPECT_LT(g.find("TILT -5"), g.find("OFF TILT\n"));
}

// The board counts what the arm really moved (also a stopped move); the Pi keeps the sum, and home drives it back.
TEST(CmdTilt, CountsTheMovesAndHomeReturnsThem) {
  const auto fw = std::filesystem::temp_directory_path() / "cmd_home_main.py";
  std::ofstream(fw) << "VERSION = \"0.7\"\n";
  // before and after each move; every command also asks once at its start
  std::vector<std::string> counted{"0.000", "0.000", "3.000", "0.000", "0.000", "1.250", "0.000", "0.000", "-4.250"};
  size_t i = 0;
  FakeBoard b([&](const std::string& line) -> std::string {
    if (line == "PING") return "OK scanner-pico 0.7\r\n";
    if (line == "TILTED") return "OK " + counted.at(i++) + "\r\n";
    return "OK\r\n";
  });
  Config cfg;
  cfg.motor.device = b.path;
  cfg.motor.firmware = fw.string();
  cfg.capture.calib_dir = empty_calib_dir("cmd_home_calib");   // no calibration: home by the count alone
  EXPECT_EQ(run_tilt(cfg, 3, 16, 10), kExitOk);
  EXPECT_EQ(run_tilt(cfg, 2, 16, 10), kExitOk);   // stopped by the board's count after 1.25 deg
  EXPECT_EQ(run_tilt_home(cfg), kExitOk);
  EXPECT_NE(b.got().find("TILT -4.250000 16.000000 30.000000\n"), std::string::npos) << b.got();
  EXPECT_DOUBLE_EQ(tilt_position(cfg), 0);
}

// A scan's tilt goes to an angle by the count, always arriving from the same side (the gear has play).
TEST(CmdTilt, ScanTiltGoesPastTheAngleAndComesBack) {
  FakeBoard b([](const std::string& line) -> std::string { return line == "TILTED" ? "OK 0.000\r\n" : "OK\r\n"; });
  Config cfg;
  cfg.capture.calib_dir = empty_calib_dir("cmd_tilt_to_calib");
  MotorBoard board(b.path);
  tilt_to(board, cfg, 20);   // from below: one move
  EXPECT_NE(b.got().find("TILT 20.000000 "), std::string::npos) << b.got();
  EXPECT_EQ(b.got().find("TILT 3.000000 "), std::string::npos) << b.got();
  tilt_to(board, cfg, -20);
  const std::string g = b.got();
  const auto first = g.find("TILT -23.000000 "), back = g.find("TILT 3.000000 ");
  ASSERT_NE(first, std::string::npos) << g;
  ASSERT_NE(back, std::string::npos) << g;
  EXPECT_LT(first, back);
}

// The arm never leaves the safe range, also not to take up the gear's play; back toward level it may always go.
TEST(CmdTilt, StaysInTheSafeRange) {
  const auto fw = std::filesystem::temp_directory_path() / "cmd_range_main.py";
  std::ofstream(fw) << "VERSION = \"0.7\"\n";
  FakeBoard b([](const std::string& line) -> std::string { return line == "PING" ? "OK scanner-pico 0.7\r\n" : line == "TILTED" ? "OK 0.000\r\n" : "OK\r\n"; });
  Config cfg;
  cfg.motor.device = b.path;
  cfg.motor.firmware = fw.string();
  cfg.capture.calib_dir = empty_calib_dir("cmd_tilt_range");
  set_tilt_position(cfg, 28);
  EXPECT_EQ(run_tilt(cfg, 5, 16, 10), kExitFail);
  EXPECT_EQ(b.got().find("TILT "), std::string::npos) << b.got();
  set_tilt_position(cfg, 40);
  EXPECT_EQ(run_tilt(cfg, 5, 16, 10), kExitFail);
  EXPECT_EQ(run_tilt(cfg, -5, 16, 10), kExitOk);
  set_tilt_position(cfg, 0);
  MotorBoard board(b.path);
  tilt_to(board, cfg, -30);
  EXPECT_NE(b.got().find("TILT -30.000000 "), std::string::npos) << b.got();
  EXPECT_EQ(b.got().find("TILT -33"), std::string::npos) << b.got();
}

// The tilt gear can stick after a rest: a fast swing both ways, back to where the arm was, never out of the safe range.
TEST(CmdTilt, LoosensTheGearAndComesBack) {
  EXPECT_EQ(tilt_loosen_angles(0, -30, 30), (std::vector<double>{15, -15, 15, -15, 0}));
  EXPECT_EQ(tilt_loosen_angles(28, -30, 30), (std::vector<double>{30, 13, 30, 13, 28}));
  EXPECT_EQ(tilt_loosen_angles(0, 0, 30), (std::vector<double>{15, 0, 15, 0, 0}));
  EXPECT_TRUE(tilt_loosen_angles(0, 0, 0).empty());      // an arm that must not move
  EXPECT_TRUE(tilt_loosen_angles(40, -30, 30).empty());  // the count is out of the range: do not swing there

  double at = 0, unread = 0, lo = 0, hi = 0;
  bool fast = true;
  FakeBoard b([&](const std::string& line) -> std::string {
    double deg, ratio, speed;
    if (line == "TILTED") { const std::string r = "OK " + std::to_string(unread) + "\r\n"; unread = 0; return r; }
    if (std::sscanf(line.c_str(), "TILT %lf %lf %lf", &deg, &ratio, &speed) == 3) {
      at += deg; unread += deg; lo = std::min(lo, at); hi = std::max(hi, at); fast = fast && speed >= 30;
    }
    return "OK\r\n";
  });
  Config cfg;
  cfg.capture.calib_dir = empty_calib_dir("cmd_loosen_calib");
  MotorBoard board(b.path);
  loosen_tilt(board, cfg);
  EXPECT_NEAR(at, 0, 1e-3);
  EXPECT_NEAR(tilt_position(cfg), 0, 1e-3);
  EXPECT_NEAR(hi, 15, 1e-3);
  EXPECT_NEAR(lo, -15, 1e-3);
  EXPECT_TRUE(fast);
}
