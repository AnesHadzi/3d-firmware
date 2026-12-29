#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include "common/config.hpp"
#include "web/projects.hpp"
namespace fs = std::filesystem;
using namespace scanner;
using namespace scanner::web;

namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/scanner_web_proj_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
nlohmann::json load(const fs::path& f) { std::ifstream in(f); return nlohmann::json::parse(in); }
}  // namespace

TEST(Projects, NameValidation) {
  EXPECT_TRUE(valid_project_name("vase01"));
  EXPECT_TRUE(valid_project_name("calib-20261208-101500"));
  EXPECT_TRUE(valid_project_name("A_b-9"));
  EXPECT_TRUE(valid_project_name(std::string(40, 'x')));
  EXPECT_FALSE(valid_project_name(std::string(41, 'x')));
  EXPECT_FALSE(valid_project_name(""));
  EXPECT_FALSE(valid_project_name(".."));
  EXPECT_FALSE(valid_project_name("../etc"));
  EXPECT_FALSE(valid_project_name("a/b"));
  EXPECT_FALSE(valid_project_name("a b"));
  EXPECT_FALSE(valid_project_name("a.b"));
  EXPECT_FALSE(valid_project_name(std::string("a\0b", 3)));
}

TEST(Projects, KindFromPrefix) {
  EXPECT_EQ(project_kind("calib-20261208-101500"), "calib");
  EXPECT_EQ(project_kind("plane-20261208-101500"), "plane");
  EXPECT_EQ(project_kind("vase"), "scan");
  EXPECT_EQ(project_kind("calibration"), "scan");
}

TEST(Projects, CreateAndList) {
  TmpDir t;
  Projects p(t.p / "sessions");
  EXPECT_TRUE(p.list().empty());
  p.create("vase", Config{});
  EXPECT_EQ(load(t.p / "sessions/vase/session.json")["name"], "vase");
  p.create("calib-20261208-101500", Config{});
  const auto l = p.list();
  ASSERT_EQ(l.size(), 2u);
  EXPECT_EQ(l[0].name, "calib-20261208-101500");
  EXPECT_EQ(l[0].kind, "calib");
  EXPECT_EQ(l[1].name, "vase");
  EXPECT_EQ(l[1].kind, "scan");
  EXPECT_EQ(l[1].modified.size(), std::string("2026-12-08T10:15:00Z").size());
  try { p.create("vase", Config{}); FAIL(); } catch (const ProjectError& e) { EXPECT_EQ(e.status, 409); }
}

TEST(Projects, ListSkipsForeignFolders) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("plane-1", Config{});
  fs::create_directories(t.p / "s/not-a-session");   // no session.json
  fs::create_directories(t.p / "s/bad.name");
  std::ofstream(t.p / "s/bad.name/session.json") << "{}";
  ASSERT_EQ(p.list().size(), 1u);
  EXPECT_EQ(p.list()[0].kind, "plane");
}

TEST(Projects, TheNewestCalibrationIsTheLastByName) {
  TmpDir t;
  Projects p(t.p / "s");
  EXPECT_FALSE(p.newest_calib());
  p.create("calib-20261209-080000", Config{});
  p.create("calib-20261208-101500", Config{});
  p.create("vase", Config{});
  EXPECT_EQ(p.newest_calib(), "calib-20261209-080000");
}

TEST(Projects, RejectsTraversalNames) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  EXPECT_THROW(p.create("../x", Config{}), ProjectError);
  EXPECT_THROW(p.remove("../s"), ProjectError);
  EXPECT_THROW(p.bytes(".."), ProjectError);
  EXPECT_TRUE(fs::exists(t.p / "s/a"));
  try { p.remove("../a"); FAIL(); } catch (const ProjectError& e) { EXPECT_EQ(e.status, 400); }
  try { p.remove("missing"); FAIL(); } catch (const ProjectError& e) { EXPECT_EQ(e.status, 404); }
}

TEST(Projects, BytesAndRemove) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  const auto empty = p.bytes("a");
  fs::create_directories(t.p / "s/a/0001_calib_0");
  std::ofstream(t.p / "s/a/0001_calib_0/cam0.png") << std::string(1000, 'x');
  EXPECT_EQ(p.bytes("a"), empty + 1000);
  p.remove("a");
  EXPECT_FALSE(fs::exists(t.p / "s/a"));
}
