#include <gtest/gtest.h>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include "common/config.hpp"
#include "geometry/ply.hpp"
#include "storage/session.hpp"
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
void touch_dir(const fs::path& d) { fs::create_directories(d); }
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

TEST(Projects, CreateOpensAndLists) {
  TmpDir t;
  Projects p(t.p / "sessions");
  EXPECT_TRUE(p.list().empty());
  EXPECT_FALSE(p.current());
  p.create("vase", Config{});
  EXPECT_TRUE(fs::is_regular_file(t.p / "sessions/vase/session.json"));
  EXPECT_EQ(load(t.p / "sessions/vase/session.json")["name"], "vase");
  ASSERT_TRUE(p.current());
  EXPECT_EQ(*p.current(), "vase");
  EXPECT_EQ(Session::current(t.p / "sessions").dir(), fs::absolute(t.p / "sessions/vase"));
  p.create("calib-20261208-101500", Config{});
  const auto l = p.list();
  ASSERT_EQ(l.size(), 2u);
  EXPECT_EQ(l[0].name, "calib-20261208-101500");
  EXPECT_EQ(l[0].kind, "calib");
  EXPECT_EQ(l[1].name, "vase");
  EXPECT_EQ(l[1].kind, "scan");
  EXPECT_EQ(l[1].stops, 0);
  EXPECT_EQ(l[1].modified.size(), std::string("2026-12-08T10:15:00Z").size());
  EXPECT_THROW(p.create("vase", Config{}), ProjectError);
  p.open("vase");
  EXPECT_EQ(*p.current(), "vase");
}

TEST(Projects, ListSkipsForeignDirsAndCountsStops) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("plane-1", Config{});
  touch_dir(t.p / "s/not-a-session");                       // no session.json
  touch_dir(t.p / "s/bad.name"); std::ofstream(t.p / "s/bad.name/session.json") << "{}";
  touch_dir(t.p / "s/plane-1/0001_laser_on_step000_0");
  touch_dir(t.p / "s/plane-1/0002_laser_off_step000_0");
  touch_dir(t.p / "s/plane-1/0003_laser_on_step001_0");
  touch_dir(t.p / "s/plane-1/0004_marker_step001_0");
  touch_dir(t.p / "s/plane-1/0005_calib_0");
  touch_dir(t.p / "s/plane-1/0006_calib_1");
  const auto l = p.list();
  ASSERT_EQ(l.size(), 1u);
  EXPECT_EQ(p.stops("plane-1"), 2);   // plane (and calib) projects: counted from the pair folders
  EXPECT_EQ(p.next_step("plane-1"), 2);
  EXPECT_EQ(p.calib_pairs("plane-1"), 2);
  EXPECT_EQ(l[0].stops, 2);
  touch_dir(t.p / "s/plane-1/0007_laser_on_step004_0");   // a gap: the next stop never reuses a number
  EXPECT_EQ(p.stops("plane-1"), 3);
  EXPECT_EQ(p.next_step("plane-1"), 5);
}

TEST(Projects, ScanStopsCountOnlyProfiles) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("vase", Config{});
  touch_dir(t.p / "s/vase/0001_laser_on_step000_0");
  touch_dir(t.p / "s/vase/0002_laser_on_step001_0");   // stop 1: capture failed or cancelled, no profile
  touch_dir(t.p / "s/vase/profiles");
  std::ofstream(t.p / "s/vase/profiles/step000.ply") << "x";
  EXPECT_EQ(p.stops("vase"), 1);
  EXPECT_EQ(p.info("vase").stops, 1);
  EXPECT_EQ(p.next_step("vase"), 2);   // never reuses the failed stop's number
}

TEST(Projects, RejectsTraversalNames) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  EXPECT_THROW(p.create("../x", Config{}), ProjectError);
  EXPECT_THROW(p.open(".."), ProjectError);
  EXPECT_THROW(p.rename("a", "../b"), ProjectError);
  EXPECT_THROW(p.copy("a", "/tmp/x"), ProjectError);
  EXPECT_THROW(p.remove("../s"), ProjectError);
  EXPECT_THROW(p.stop_files(".."), ProjectError);
  EXPECT_TRUE(fs::exists(t.p / "s/a"));
  try { p.open("../a"); } catch (const ProjectError& e) { EXPECT_EQ(e.status, 400); }
  try { p.open("missing"); } catch (const ProjectError& e) { EXPECT_EQ(e.status, 404); }
}

TEST(Projects, RenameKeepsCurrent) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  p.rename("a", "b");
  EXPECT_FALSE(fs::exists(t.p / "s/a"));
  EXPECT_TRUE(fs::is_regular_file(t.p / "s/b/session.json"));
  EXPECT_EQ(load(t.p / "s/b/session.json")["name"], "b");
  ASSERT_TRUE(p.current());
  EXPECT_EQ(*p.current(), "b");
  p.create("c", Config{});
  EXPECT_THROW(p.rename("b", "c"), ProjectError);   // exists
  EXPECT_THROW(p.rename("zz", "y"), ProjectError);  // missing
}

TEST(Projects, CopyOpensTheCopy) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  touch_dir(t.p / "s/a/profiles");
  std::ofstream(t.p / "s/a/profiles/step000.ply") << "x";
  p.copy("a", "a2");
  EXPECT_TRUE(fs::exists(t.p / "s/a/profiles/step000.ply"));
  EXPECT_TRUE(fs::exists(t.p / "s/a2/profiles/step000.ply"));
  EXPECT_EQ(load(t.p / "s/a2/session.json")["name"], "a2");
  EXPECT_EQ(*p.current(), "a2");
  EXPECT_THROW(p.copy("a", "a2"), ProjectError);
}

TEST(Projects, RemoveClearsCurrent) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  p.create("b", Config{});
  p.remove("a");
  EXPECT_FALSE(fs::exists(t.p / "s/a"));
  EXPECT_EQ(*p.current(), "b");
  p.remove("b");
  EXPECT_FALSE(p.current());
  EXPECT_THROW(p.remove("b"), ProjectError);
}

TEST(Projects, SaveWritesProjectJson) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  p.save("a", "detailed");
  const auto j = load(t.p / "s/a/project.json");
  EXPECT_EQ(j["name"], "a");
  EXPECT_EQ(j["mode"], "detailed");
  EXPECT_TRUE(j["saved_at"].is_string());
}

TEST(Projects, StopFilesAndMergeExport) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  const fs::path prof = t.p / "s/a/profiles";
  touch_dir(prof);
  write_ply(prof / "step001.ply", {{cv::Vec3f(4, 5, 6), 0.5f, 2}});
  write_ply(prof / "step000.ply", {{cv::Vec3f(1, 2, 3), 1.0f, 1}, {cv::Vec3f(-1.5f, 0, 2), 0.25f, 2}});
  std::ofstream(prof / "step000.json") << "{}";
  std::ofstream(prof / "other.ply") << "x";
  EXPECT_EQ(p.stop_files("a"), (std::vector<std::string>{"step000.ply", "step001.ply"}));

  const std::string ply = merge_export(p.dir("a"), "ply");
  const fs::path out = t.p / "merged.ply";
  { std::ofstream o(out, std::ios::binary); o << ply; }
  const auto pts = read_ply(out);
  ASSERT_EQ(pts.size(), 3u);
  EXPECT_EQ(pts[0].X, cv::Vec3f(1, 2, 3));
  EXPECT_EQ(pts[1].source, 2);
  EXPECT_FLOAT_EQ(pts[1].weight, 0.25f);
  EXPECT_EQ(pts[2].X, cv::Vec3f(4, 5, 6));

  EXPECT_EQ(merge_export(p.dir("a"), "xyz"), "1.0000 2.0000 3.0000\n-1.5000 0.0000 2.0000\n4.0000 5.0000 6.0000\n");
  EXPECT_THROW(merge_export(p.dir("a"), "stl"), ProjectError);
}

TEST(Projects, MergeExportEmptyProject) {
  TmpDir t;
  Projects p(t.p / "s");
  p.create("a", Config{});
  EXPECT_EQ(merge_export(p.dir("a"), "xyz"), "");
  EXPECT_NE(merge_export(p.dir("a"), "ply").find("element vertex 0\n"), std::string::npos);
}
