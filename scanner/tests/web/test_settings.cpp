#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include "web/projects.hpp"
#include "web/settings.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
using namespace scanner::web;

namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/scanner_settings_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
int status_of(const std::function<void()>& f) {
  try { f(); } catch (const ProjectError& e) { return e.status; }
  return 0;
}
}  // namespace

TEST(Settings, DefaultsUpdateAndPersist) {
  TmpDir d;
  const fs::path f = d.p / "sub/settings.json";   // parent created on first write
  Settings s(f);
  EXPECT_EQ(s.get(), (json{{"mode", "auto"}, {"finish", "normal"}, {"export_format", "ply"}}));
  EXPECT_EQ(s.update({{"mode", "quick"}})["mode"], "quick");
  s.update({{"finish", "shiny"}, {"export_format", "xyz"}});
  EXPECT_EQ(Settings(f).get(), (json{{"mode", "quick"}, {"finish", "shiny"}, {"export_format", "xyz"}}));
  EXPECT_FALSE(fs::exists(f.string() + ".tmp"));
}

TEST(Settings, RejectsUnknownKeysAndValues) {
  TmpDir d;
  Settings s(d.p / "settings.json");
  EXPECT_EQ(status_of([&] { s.update({{"ssh", "on"}}); }), 400);
  EXPECT_EQ(status_of([&] { s.update({{"mode", "turbo"}}); }), 400);
  EXPECT_EQ(status_of([&] { s.update({{"mode", 3}}); }), 400);
  EXPECT_EQ(status_of([&] { s.update(json::array()); }), 400);
  EXPECT_FALSE(fs::exists(d.p / "settings.json"));   // nothing written
}

TEST(Settings, BrokenOrForeignFileGivesDefaults) {
  TmpDir d;
  std::ofstream(d.p / "settings.json") << "{not json";
  Settings s(d.p / "settings.json");
  EXPECT_EQ(s.get()["mode"], "auto");
  std::ofstream(d.p / "settings.json") << R"({"mode": "turbo", "finish": "dark", "x": 1})";
  EXPECT_EQ(s.get(), (json{{"mode", "auto"}, {"finish", "dark"}, {"export_format", "ply"}}));
  EXPECT_EQ(s.update({{"mode", "detailed"}})["finish"], "dark");
}
