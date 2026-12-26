#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "cli/commands.hpp"
#include "support/fake_board.hpp"
using namespace scanner;

// The motor holds the arm, so no OFF after the move; the gear ratio and the speed go with the command.
TEST(CmdTilt, SendsTheRatioAndKeepsHolding) {
  const auto fw = std::filesystem::temp_directory_path() / "cmd_tilt_main.py";
  std::ofstream(fw) << "VERSION = \"0.6\"\n";
  FakeBoard b([](const std::string& line) -> std::string { return line == "PING" ? "OK scanner-pico 0.6\r\n" : "OK\r\n"; });
  Config cfg;
  cfg.motor.device = b.path;
  cfg.motor.firmware = fw.string();
  EXPECT_DOUBLE_EQ(cfg.motor.tilt_ratio, 16);
  EXPECT_DOUBLE_EQ(cfg.motor.tilt_deg_per_s, 10);
  EXPECT_EQ(run_tilt(cfg, -5, 16, 15), kExitOk);
  const std::string g = b.got();
  EXPECT_NE(g.find("TILT -5.000000 16.000000 15.000000\n"), std::string::npos) << g;
  EXPECT_EQ(g.find("OFF"), std::string::npos) << g;
}
