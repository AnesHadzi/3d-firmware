#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include "io/motor_update.hpp"
#include "support/fake_board.hpp"
using namespace scanner;

namespace {
std::filesystem::path source_file() {
  const auto f = std::filesystem::temp_directory_path() / "motor_update_main.py";
  std::ofstream(f) << "VERSION = \"0.3\"\nprint('hi')\n";
  return f;
}
}
TEST(MotorUpdate, ReadsTheVersion) {
  EXPECT_EQ(firmware_version("x = 1\nVERSION = \"0.3\"\n"), "0.3");
  EXPECT_EQ(firmware_version("x = 1\n"), "");
}
TEST(MotorUpdate, SameVersionWritesNothing) {
  FakeBoard b([](const std::string&) { return "OK scanner-pico 0.3\r\n"; });
  EXPECT_FALSE(ensure_firmware(b.path, source_file()));
  EXPECT_EQ(b.got().find('\x01'), std::string::npos);
}
// Raw REPL: ctrl-A enters it, ctrl-D runs what was sent and answers "OK<stdout>\x04<stderr>\x04>".
TEST(MotorUpdate, OldVersionWritesMainNewThenRenames) {
  std::atomic<bool> updated{false};
  FakeBoard b([&](const std::string& line) -> std::string {
    if (line == "\x04") return "";   // the soft reset at the end
    if (line.find('\x01') != std::string::npos) return "raw REPL; CTRL-B to exit\r\n>";
    if (line.find('\x04') != std::string::npos) {
      if (line.find("os.rename") != std::string::npos) updated = true;
      return "OK\x04\x04>";
    }
    if (line.find("PING") != std::string::npos) return updated ? "OK scanner-pico 0.3\r\n" : "OK scanner-pico 0.2\r\n";
    return "";
  });
  EXPECT_TRUE(ensure_firmware(b.path, source_file()));
  const std::string g = b.got();
  EXPECT_LT(g.find("main.new"), g.find("os.rename('main.new','main.py')"));
}
