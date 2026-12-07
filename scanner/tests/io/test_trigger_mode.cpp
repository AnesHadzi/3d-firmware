#include <gtest/gtest.h>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include "common/errors.hpp"
#include "io/trigger_mode.hpp"
namespace fs = std::filesystem;
using namespace scanner;
namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/t6_trig_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
std::string slurp(const fs::path& p) { std::ifstream in(p); std::string s; in >> s; return s; }
}  // namespace

TEST(TriggerMode, OneIsEnabled) {
  TmpDir d; fs::path f = d.p / "trigger_mode";
  std::ofstream(f) << "1\n";
  EXPECT_TRUE(trigger_mode_enabled(f));
  EXPECT_NO_THROW(ensure_trigger_mode(f));
  EXPECT_EQ(slurp(f), "1");
}

TEST(TriggerMode, ZeroIsWrittenToOne) {
  TmpDir d; fs::path f = d.p / "trigger_mode";
  std::ofstream(f) << "0\n";
  EXPECT_FALSE(trigger_mode_enabled(f));
  ensure_trigger_mode(f);
  EXPECT_EQ(slurp(f), "1");
  EXPECT_TRUE(trigger_mode_enabled(f));
}

TEST(TriggerMode, MissingFileThrowsWithModprobeHint) {
  TmpDir d; fs::path f = d.p / "trigger_mode";
  EXPECT_FALSE(trigger_mode_enabled(f));
  try {
    ensure_trigger_mode(f);
    FAIL() << "expected HardwareError";
  } catch (const HardwareError& e) {
    EXPECT_NE(std::string(e.what()).find("options imx296 trigger_mode=1"), std::string::npos) << e.what();
  }
}
