#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "cli/commands.hpp"
#include "support/fake_board.hpp"
using namespace scanner;

// A motor left powered holds the disc, which has to turn freely by hand (turntable calibration).
TEST(CmdMove, ReleasesTheMotorAfterTheTurn) {
  const auto fw = std::filesystem::temp_directory_path() / "cmd_move_main.py";
  std::ofstream(fw) << "VERSION = \"0.3\"\n";
  FakeBoard b([](const std::string& line) -> std::string { return line == "PING" ? "OK scanner-pico 0.3\r\n" : "OK\r\n"; });
  Config cfg;
  cfg.motor.device = b.path;
  cfg.motor.firmware = fw.string();
  EXPECT_EQ(run_move(cfg, 30), kExitOk);
  const std::string g = b.got();
  ASSERT_NE(g.find("OFF\n"), std::string::npos);
  EXPECT_LT(g.find("MOVE 30"), g.find("OFF\n"));
}
