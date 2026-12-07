#include <gtest/gtest.h>
#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include "common/errors.hpp"
#include "io/pulse_source.hpp"
namespace fs = std::filesystem;
using namespace scanner;
namespace scanner {
struct SysfsPwmTestAccess {
  static void set_writer(SysfsPwm& p, SysfsPwm::Writer w) { p.write_ = std::move(w); }
};
}  // namespace scanner
namespace {
std::string slurp(const fs::path& p) {
  std::ifstream in(p); std::string s; std::getline(in, s); return s;
}
void touch(const fs::path& p, const std::string& v = "0") { std::ofstream(p) << v << "\n"; }

// Fake /sys/class/pwm: pwmchip0 = the fan PWM (1f00080000.pwm), pwmchip2 = RP1 PWM0 (1f00098000.pwm).
struct FakeSysfs {
  fs::path root;
  explicit FakeSysfs(bool with_rp1 = true, bool with_channel = true) {
    char tmpl[] = "/tmp/t6_pwm_XXXXXX";
    root = mkdtemp(tmpl);
    add_chip("pwmchip0", "../../devices/platform/axi/1000120000.pcie/1f00080000.pwm", false);
    if (with_rp1) add_chip("pwmchip2", "../../devices/platform/axi/1000120000.pcie/1f00098000.pwm", with_channel);
  }
  ~FakeSysfs() { std::error_code ec; fs::remove_all(root, ec); }
  void add_chip(const std::string& name, const std::string& target, bool with_channel) {
    fs::path c = root / name;
    fs::create_directories(c);
    fs::create_symlink(target, c / "device");
    touch(c / "export", ""); touch(c / "npwm", "4");
    if (with_channel) {   // no kernel here to create the channel on export
      fs::create_directories(c / "pwm2");
      for (auto f : {"period", "duty_cycle", "polarity", "enable"}) touch(c / "pwm2" / f, "0");
      touch(c / "pwm2" / "polarity", "normal");
    }
  }
};

// Writer that behaves like the kernel's sysfs PWM on the fake files: every attribute write applies the whole state
// and is rejected with EINVAL if period is 0 or duty_cycle > period; polarity cannot change while enabled; writing
// export creates pwmN/ (period 0, disabled). The first `eacces` writes into pwmN/ fail with EACCES (udev not done).
struct KernelSim {
  fs::path chip;
  std::vector<std::string> log;   // "attr=value" of every accepted write, in order
  int eacces = 0;
  long long num(const fs::path& f) { return std::atoll(slurp(f).c_str()); }
  int operator()(const fs::path& file, const std::string& v) {
    const std::string a = file.filename().string();
    const fs::path d = file.parent_path();
    if (a == "export") {
      const fs::path ch = chip / ("pwm" + v);
      fs::create_directories(ch);
      for (auto f : {"period", "duty_cycle", "enable"}) touch(ch / f, "0");
      touch(ch / "polarity", "normal");
      touch(file, v);
      log.push_back(a + "=" + v);
      return 0;
    }
    if (eacces > 0) { --eacces; return EACCES; }
    long long period = num(d / "period"), duty = num(d / "duty_cycle");
    const bool enabled = slurp(d / "enable") == "1";
    if (a == "period") period = std::atoll(v.c_str());
    if (a == "duty_cycle") duty = std::atoll(v.c_str());
    if (period == 0 || duty > period) return EINVAL;
    if (a == "polarity" && enabled) return EBUSY;
    touch(file, v);
    log.push_back(a + "=" + v);
    return 0;
  }
};
}  // namespace

TEST(SysfsPwm, PicksChipByDeviceSuffix) {
  FakeSysfs s;
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  EXPECT_EQ(pwm.channel_dir(), s.root / "pwmchip2" / "pwm2");
}

TEST(SysfsPwm, StartWritesNanosecondsInversedAndEnables) {
  FakeSysfs s;
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  pwm.start(10, 2000);
  fs::path d = s.root / "pwmchip2" / "pwm2";
  EXPECT_EQ(slurp(d / "period"), "100000000");
  EXPECT_EQ(slurp(d / "duty_cycle"), "1985740");   // (2000 - 14.26) us
  EXPECT_EQ(slurp(d / "polarity"), "inversed");
  EXPECT_EQ(slurp(d / "enable"), "1");
  // The fan chip is untouched.
  EXPECT_FALSE(fs::exists(s.root / "pwmchip0" / "pwm2"));
  pwm.stop();
  EXPECT_EQ(slurp(d / "enable"), "0");
  EXPECT_NO_THROW(pwm.stop());   // idempotent
  EXPECT_EQ(slurp(d / "enable"), "0");
}

TEST(SysfsPwm, DestructorStops) {
  FakeSysfs s;
  { SysfsPwm pwm(s.root, "1f00098000.pwm", 2); pwm.start(50, 1000); }
  EXPECT_EQ(slurp(s.root / "pwmchip2" / "pwm2" / "enable"), "0");
}

TEST(SysfsPwm, ExposureTooLongForPeriodThrows) {
  FakeSysfs s;
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  EXPECT_THROW(pwm.start(10, 99900), HardwareError);      // period 100000 us - 100 us
  EXPECT_THROW(pwm.start(10, 150000), HardwareError);
  EXPECT_EQ(slurp(s.root / "pwmchip2" / "pwm2" / "enable"), "0");
  EXPECT_NO_THROW(pwm.start(10, 99899));
  EXPECT_THROW(pwm.start(0, 1000), HardwareError);
}

TEST(SysfsPwm, NoMatchingChipListsChipsFound) {
  FakeSysfs s(/*with_rp1=*/false);
  try {
    SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
    FAIL() << "expected HardwareError";
  } catch (const HardwareError& e) {
    std::string msg = e.what();
    EXPECT_NE(msg.find("pwmchip0"), std::string::npos) << msg;
    EXPECT_NE(msg.find("1f00080000.pwm"), std::string::npos) << msg;
    EXPECT_NE(msg.find("1f00098000.pwm"), std::string::npos) << msg;
  }
}

TEST(SysfsPwm, ExportsMissingChannelAndFailsIfItNeverAppears) {
  FakeSysfs s(true, /*with_channel=*/false);
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  EXPECT_THROW(pwm.start(10, 2000), HardwareError);   // waits up to 1 s for pwm2/
  EXPECT_EQ(slurp(s.root / "pwmchip2" / "export"), "2");
  EXPECT_NO_THROW(pwm.stop());                          // nothing to stop
}

TEST(SysfsPwm, FreshChannelWritesPeriodDutyPolarityThenEnable) {
  FakeSysfs s;   // pwm2 exported, period 0, enable 0: the state right after the first export after boot
  KernelSim k;
  k.chip = s.root / "pwmchip2";
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  SysfsPwmTestAccess::set_writer(pwm, [&k](const fs::path& f, const std::string& v) { return k(f, v); });
  EXPECT_NO_THROW(pwm.stop());   // period 0: nothing written, nothing thrown
  EXPECT_TRUE(k.log.empty());
  ASSERT_NO_THROW(pwm.start(10, 2000));
  const std::vector<std::string> want = {"period=100000000", "duty_cycle=1985740", "polarity=inversed", "enable=1"};
  EXPECT_EQ(k.log, want);
  k.log.clear();
  pwm.stop();
  EXPECT_EQ(k.log, std::vector<std::string>{"enable=0"});
  k.log.clear();
  pwm.stop();   // already disabled: no write
  EXPECT_TRUE(k.log.empty());
}

TEST(SysfsPwm, EnabledChannelWithLongDutyIsDisabledThenDutyBeforePeriod) {
  FakeSysfs s;
  const fs::path d = s.root / "pwmchip2" / "pwm2";
  touch(d / "period", "100000000"); touch(d / "duty_cycle", "50000000"); touch(d / "enable", "1");
  touch(d / "polarity", "inversed");
  KernelSim k;
  k.chip = s.root / "pwmchip2";
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  SysfsPwmTestAccess::set_writer(pwm, [&k](const fs::path& f, const std::string& v) { return k(f, v); });
  ASSERT_NO_THROW(pwm.start(50, 1000));   // period 20 ms < old duty 50 ms
  const std::vector<std::string> want = {"enable=0", "duty_cycle=985740", "period=20000000", "duty_cycle=985740",
                                         "polarity=inversed", "enable=1"};
  EXPECT_EQ(k.log, want);
}

TEST(SysfsPwm, ExportThenRetriesWhileUdevFixesPermissions) {
  FakeSysfs s(true, /*with_channel=*/false);
  KernelSim k;
  k.chip = s.root / "pwmchip2";
  k.eacces = 5;
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  SysfsPwmTestAccess::set_writer(pwm, [&k](const fs::path& f, const std::string& v) { return k(f, v); });
  ASSERT_NO_THROW(pwm.start(10, 2000));
  const std::vector<std::string> want = {"export=2", "period=100000000", "duty_cycle=1985740", "polarity=inversed",
                                         "enable=1"};
  EXPECT_EQ(k.log, want);
  EXPECT_EQ(k.eacces, 0);
}

TEST(SysfsPwm, PersistentPermissionErrorFailsAfterAboutOneSecond) {
  FakeSysfs s(true, /*with_channel=*/false);
  KernelSim k;
  k.chip = s.root / "pwmchip2";
  k.eacces = 1000000;
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  SysfsPwmTestAccess::set_writer(pwm, [&k](const fs::path& f, const std::string& v) { return k(f, v); });
  const auto t0 = std::chrono::steady_clock::now();
  try {
    pwm.start(10, 2000);
    FAIL() << "expected HardwareError";
  } catch (const HardwareError& e) {
    EXPECT_NE(std::string(e.what()).find("gpio"), std::string::npos) << e.what();
  }
  const double s_el = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  EXPECT_GT(s_el, 0.8);
  EXPECT_LT(s_el, 3.0);
  EXPECT_NO_THROW(pwm.stop());   // exported, period 0: left alone
}

TEST(SysfsPwm, NoPermissionRetryWithoutExport) {
  FakeSysfs s;
  KernelSim k;
  k.chip = s.root / "pwmchip2";
  k.eacces = 1000000;
  SysfsPwm pwm(s.root, "1f00098000.pwm", 2);
  SysfsPwmTestAccess::set_writer(pwm, [&k](const fs::path& f, const std::string& v) { return k(f, v); });
  const auto t0 = std::chrono::steady_clock::now();
  EXPECT_THROW(pwm.start(10, 2000), HardwareError);
  EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count(), 0.5);
}
