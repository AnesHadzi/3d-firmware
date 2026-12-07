#include <gtest/gtest.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include "cli/hardware.hpp"
namespace fs = std::filesystem;
using namespace scanner;
namespace {
struct FakePwmSysfs {
  fs::path root, ch;
  FakePwmSysfs() {
    char tmpl[] = "/tmp/off_pwm_XXXXXX";
    root = mkdtemp(tmpl);
    const fs::path c = root / "pwmchip2";
    fs::create_directories(c);
    fs::create_symlink("../../devices/platform/axi/1000120000.pcie/1f00098000.pwm", c / "device");
    ch = c / "pwm2";
  }
  ~FakePwmSysfs() { std::error_code ec; fs::remove_all(root, ec); }
  void export_channel(const std::string& enable) {
    fs::create_directories(ch);
    std::ofstream(ch / "enable") << enable << "\n";
  }
  std::string enable() { std::ifstream in(ch / "enable"); std::string s; in >> s; return s; }
};
}  // namespace

TEST(CliOff, PwmNotExportedIsNothingToDo) {
  FakePwmSysfs s;
  std::string what;
  EXPECT_TRUE(disable_pwm_if_enabled(s.root, "1f00098000.pwm", 2, what));
  EXPECT_NE(what.find("not exported"), std::string::npos) << what;
  EXPECT_FALSE(fs::exists(s.ch));   // never exports
}

TEST(CliOff, DisablesAnEnabledChannelAndLeavesADisabledOneAlone) {
  FakePwmSysfs s;
  std::string what;
  s.export_channel("1");
  EXPECT_TRUE(disable_pwm_if_enabled(s.root, "1f00098000.pwm", 2, what));
  EXPECT_EQ(s.enable(), "0");
  fs::permissions(s.ch / "enable", fs::perms::owner_read);   // a write would now fail (unless root)
  EXPECT_TRUE(disable_pwm_if_enabled(s.root, "1f00098000.pwm", 2, what));
  EXPECT_NE(what.find("already disabled"), std::string::npos) << what;
}

TEST(CliOff, NoChipIsNothingToDo) {
  FakePwmSysfs s;
  std::string what;
  EXPECT_TRUE(disable_pwm_if_enabled(s.root, "deadbeef.pwm", 2, what));
  EXPECT_NE(what.find("no pwmchip"), std::string::npos) << what;
}
