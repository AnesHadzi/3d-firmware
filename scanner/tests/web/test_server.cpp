#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <thread>
#include <unistd.h>
#include <httplib.h>
#include <nlohmann/json.hpp>
#include "geometry/ply.hpp"
#include "web/server.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
using namespace scanner;
using namespace scanner::web;
using namespace std::chrono_literals;

namespace {
std::string slurp(const fs::path& f) {
  std::ifstream in(f);
  return std::string(std::istreambuf_iterator<char>(in), {});
}
// A running server on an ephemeral port with a fake CLI (shell script logging its arguments to calls.txt).
// If the file `slow` exists, the fake CLI's stop-set waits until it is removed (or SIGTERM).
struct Fixture {
  fs::path dir;
  std::unique_ptr<Server> server;
  std::thread thread;
  int port = 0;
  explicit Fixture(std::chrono::milliseconds lock_timeout = 10s) {
    char t[] = "/tmp/scanner_web_srv_XXXXXX";
    dir = mkdtemp(t);
    fs::create_directories(dir / "www");
    std::ofstream(dir / "www/index.html") << "<html>scanner</html>";
    fs::create_directories(dir / "three/build");
    std::ofstream(dir / "three/build/three.module.js") << "export const R = 111;";
    std::ofstream(dir / "scanner.json") << R"({"capture": {"frames_per_set": 4}})";
    const fs::path cli = dir / "fake_cli.sh";
    std::ofstream(cli) << "#!/bin/sh\n"
                          "echo \"$*\" >> '" << (dir / "calls.txt").string() << "'\n"
                          "echo \"fake $3\"\n"
                          "if [ \"$3\" = preview ]; then\n"
                          "  trap 'echo terminated; exit 143' TERM\n"
                          "  while [ -f '" << (dir / "slow").string() << "' ]; do sleep 0.05; done\n"
                          "fi\n"
                          "if [ \"$3\" = stop-set ] || [ \"$3\" = scan ] || [ \"$3\" = scan-pose ]; then\n"
                          "  trap 'echo terminated; exit 143' TERM\n"
                          "  while [ -f '" << (dir / "slow").string() << "' ]; do sleep 0.05; done\n"
                          "fi\n"
                          "if [ \"$3\" = pose ]; then\n"
                          "  for a; do out=$a; done\n"
                          "  case \"$out\" in *.json) echo '{\"ok\": false}' > \"$out\";; esac\n"
                          "  if [ -f '" << (dir / "fail_pose").string() << "' ]; then echo 'pose failed' >&2; exit 1; fi\n"
                          "  case \"$out\" in *.json) echo '{\"ok\": true, \"turn_deg\": 1.5, \"rig_from_turntable\": {}}' > \"$out\";; esac\n"
                          "  if [ \"$4\" = --hold ]; then trap 'echo terminated; exit 143' TERM; while true; do sleep 0.05; done; fi\n"
                          "fi\n"
                          "if [ \"$3\" = move ] && [ -f '" << (dir / "fail_move").string() << "' ]; then exit 1; fi\n"
                          "if [ \"$3\" = calibrate ]; then echo 'calib failed' >&2; exit 4; fi\n"
                          "if { [ \"$3\" = stop-set ] || [ \"$3\" = scan ] || [ \"$3\" = scan-pose ]; } && [ -f '" << (dir / "fail_stop_set").string() << "' ]; then exit 1; fi\n"
                          "exit 0\n";
    fs::permissions(cli, fs::perms::owner_all);
    ServerOptions o;
    o.cfg.capture.sessions_dir = (dir / "sessions").string();
    o.cfg.capture.calib_dir = (dir / "calib").string();
    o.cfg.capture.frames_per_set = 4;
    o.config_path = dir / "scanner.json";
    o.cli = cli.string();
    o.web_root = dir / "www";
    o.three_root = dir / "three";
    o.hwcheck = cli.string();
    o.lock_timeout = lock_timeout;
    o.kill_after = 2s;
    o.net.prefix = {};
    o.net.nmcli = cli.string();          // network routes: the fake CLI logs the call, prints nothing and succeeds
    o.net.raspi_config = cli.string();
    o.net.hostnamectl = cli.string();
    o.net.sed = cli.string();
    o.net.systemctl = cli.string();
    o.settings_path = dir / "settings.json";
    o.preview_dir = dir / "preview";
    o.cfg.motor.device = (dir / "motor").string();   // absent: no motor board, unless a test creates it
    o.scan_dir = dir / "scan";
    o.preview_save_dir = dir / "frames";
    // Fake updater: verify accepts files containing GOOD; install is only logged by the fake launcher.
    const fs::path upd = dir / "fake_updater.sh";
    std::ofstream(upd) << "#!/bin/sh\n"
                          "if grep -q GOOD \"$2\"; then echo '{\"version\":\"9.9.9\",\"installed\":\"0.2.0\"}'; exit 0; fi\n"
                          "echo 'signature check failed: not an official scanner update' >&2; exit 1\n";
    fs::permissions(upd, fs::perms::owner_all);
    const fs::path launch = dir / "fake_launch.sh";
    std::ofstream(launch) << "#!/bin/sh\necho \"launch $*\" >> '" << (dir / "calls.txt").string() << "'\n";
    fs::permissions(launch, fs::perms::owner_all);
    o.updater = upd.string();
    o.update_dir = dir / "updates";
    o.update_state = dir / "update-state";
    o.update_launch = {launch.string()};
    o.update_active = {"test", "-f", (dir / "installing").string()};
    server = std::make_unique<Server>(o);
    port = server->bind_to_any_port("127.0.0.1");
    thread = std::thread([this] { server->listen_after_bind(); });
    httplib::Client c("127.0.0.1", port);
    for (int i = 0; i < 200 && !c.Get("/api/status"); ++i) std::this_thread::sleep_for(10ms);
  }
  ~Fixture() {
    server->stop();
    thread.join();
    server.reset();
    std::error_code ec;
    fs::remove_all(dir, ec);
  }
  httplib::Client client(const std::string& id = "A") const {
    httplib::Client c("127.0.0.1", port);
    if (!id.empty()) c.set_default_headers({{"X-Client-Id", id}, {"User-Agent", "Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) Chrome/120.0 Safari/537.36"}});
    c.set_read_timeout(10, 0);
    return c;
  }
  std::string calls() const { return slurp(dir / "calls.txt"); }
  void wait_idle() const { server->jobs().wait(); }
};
json J(const httplib::Result& r) { return json::parse(r->body); }
httplib::Result post(httplib::Client& c, const std::string& path, const json& body = json::object()) {
  return c.Post(path, body.dump(), "application/json");
}
}  // namespace

TEST(WebServer, DescribeAgent) {
  EXPECT_EQ(describe_agent("Mozilla/5.0 (Macintosh; Intel Mac OS X 10_15_7) AppleWebKit/537.36 Chrome/120.0 Safari/537.36"),
            "Chrome on macOS");
  EXPECT_EQ(describe_agent("Mozilla/5.0 (Windows NT 10.0; Win64; x64; rv:121.0) Gecko/20100101 Firefox/121.0"),
            "Firefox on Windows");
  EXPECT_EQ(describe_agent("Mozilla/5.0 (iPhone; CPU iPhone OS 17_0 like Mac OS X) Version/17.0 Safari/604.1"),
            "Safari on iOS");
  EXPECT_EQ(describe_agent(""), "Browser");
}

TEST(WebServer, StatusOwnerAndInUse) {
  Fixture f;
  auto a = f.client("A"), b = f.client("B"), none = f.client("");
  auto r = a.Get("/api/status");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  json j = J(r);
  EXPECT_TRUE(j["owner"]);
  EXPECT_TRUE(j["in_use"].is_null());
  EXPECT_EQ(j["job"]["state"], "idle");
  EXPECT_EQ(j["calib"]["cameras"], false);
  EXPECT_EQ(j["calib"]["plane"], false);
  EXPECT_TRUE(j["project"].is_null());

  j = J(b.Get("/api/status"));
  EXPECT_FALSE(j["owner"]);
  EXPECT_EQ(j["in_use"]["ip"], "127.0.0.1");
  EXPECT_EQ(j["in_use"]["agent"], "Chrome on macOS");
  EXPECT_TRUE(j["in_use"]["since"].is_string());
  EXPECT_EQ(j["job"]["state"], "idle");
  EXPECT_TRUE(j["calib"].is_null());
  EXPECT_TRUE(j["project"].is_null());

  EXPECT_EQ(none.Get("/api/status")->status, 400);
  EXPECT_EQ(b.Get("/api/projects")->status, 403);
  EXPECT_EQ(post(b, "/api/scan")->status, 403);
}

TEST(WebServer, LockExpiresAndOtherClientTakesOver) {
  Fixture f(300ms);
  auto a = f.client("A"), b = f.client("B");
  EXPECT_TRUE(J(a.Get("/api/status"))["owner"]);
  EXPECT_FALSE(J(b.Get("/api/status"))["owner"]);
  std::this_thread::sleep_for(500ms);
  EXPECT_TRUE(J(b.Get("/api/status"))["owner"]);
  EXPECT_FALSE(J(a.Get("/api/status"))["owner"]);
}

TEST(WebServer, LockExpiryCancelsRunningJob) {
  Fixture f(300ms);
  auto a = f.client("A");
  ASSERT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 200);
  std::ofstream(f.dir / "slow") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  EXPECT_TRUE(f.server->jobs().running());
  // No more requests from A: the timer thread drops the lease and cancels the job.
  for (int i = 0; i < 300 && f.server->jobs().running(); ++i) std::this_thread::sleep_for(10ms);
  EXPECT_FALSE(f.server->jobs().running());
  EXPECT_EQ(f.server->jobs().status().state, JobState::Failed);
  EXPECT_NE(f.calls().find("off"), std::string::npos);
  fs::remove(f.dir / "slow");
}

TEST(WebServer, ProjectsLifecycle) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(J(a.Get("/api/projects")), json::array());
  ASSERT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 200);
  EXPECT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 409);
  EXPECT_EQ(post(a, "/api/projects", {{"name", "../x"}})->status, 400);
  EXPECT_EQ(post(a, "/api/projects", {{"nom", "x"}})->status, 400);
  EXPECT_EQ(a.Post("/api/projects", "not json", "application/json")->status, 400);
  json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["project"], (json{{"name", "vase"}, {"stops", 0}, {"kind", "scan"}}));

  ASSERT_EQ(post(a, "/api/projects/vase/rename", {{"to", "jug"}})->status, 200);
  EXPECT_EQ(J(a.Get("/api/status"))["project"]["name"], "jug");
  ASSERT_EQ(post(a, "/api/projects/jug/copy", {{"to", "jug2"}})->status, 200);
  EXPECT_EQ(J(a.Get("/api/status"))["project"]["name"], "jug2");
  ASSERT_EQ(post(a, "/api/projects/jug/open")->status, 200);
  EXPECT_EQ(J(a.Get("/api/status"))["project"]["name"], "jug");
  EXPECT_EQ(post(a, "/api/projects/missing/open")->status, 404);
  EXPECT_EQ(post(a, "/api/projects/bad.name/open")->status, 400);
  EXPECT_EQ(post(a, "/api/projects/jug/rename", {{"to", "a/b"}})->status, 400);

  ASSERT_EQ(post(a, "/api/project/save", {{"mode", "auto"}})->status, 200);
  EXPECT_EQ(json::parse(slurp(f.dir / "sessions/jug/project.json"))["mode"], "auto");

  const json list = J(a.Get("/api/projects"));
  ASSERT_EQ(list.size(), 2u);
  EXPECT_EQ(list[0]["name"], "jug");
  EXPECT_EQ(list[0]["kind"], "scan");
  EXPECT_EQ(list[0]["stops"], 0);
  EXPECT_TRUE(list[0]["modified"].is_string());

  EXPECT_EQ(a.Delete("/api/projects/jug")->status, 200);
  EXPECT_EQ(a.Delete("/api/projects/jug")->status, 404);
  EXPECT_TRUE(J(a.Get("/api/status"))["project"].is_null());
  EXPECT_EQ(post(a, "/api/project/save", {{"mode", "auto"}})->status, 400);
}

TEST(WebServer, ScanRunsContinuousScanInRam) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(a.Get("/files/scan.ply")->status, 404);
  EXPECT_EQ(a.Get("/api/scan/stream")->status, 404);
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  f.wait_idle();
  const std::string cfg = (f.dir / "scanner.json").string();
  const std::string scan_dir = (f.dir / "scan").string(), pose = scan_dir + "/pose.json";
  EXPECT_EQ(f.calls(), "--config " + cfg + " pose --out " + pose + "\n--config " + cfg + " scan-pose --out " + scan_dir + " --pose " + pose + "\n");
  const json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["job"]["name"], "scan");
  EXPECT_EQ(st["job"]["state"], "done");
  EXPECT_EQ(st["job"]["log"], (json{"fake pose", "fake scan-pose"}));
  EXPECT_TRUE(st["scan"].is_null());   // the fake CLI wrote nothing

  // What the real scan leaves: a PLY with 2 points. The next scan removes it.
  {
    PlyAppender p(f.dir / "scan/scan.ply");
    p.append({{{1, 2, 3}, 0.5f, 2, 0, 1.f, 2.f}, {{4, 5, 6}, 0.5f, 2, 1, 3.f, 4.f}});
  }
  EXPECT_EQ(J(a.Get("/api/status"))["scan"]["points"], 2);
  EXPECT_EQ(a.Get("/files/scan.ply")->status, 200);
  const auto all = a.Get("/api/scan/stream");   // the job is done: sends what exists and ends
  ASSERT_EQ(all->status, 200);
  EXPECT_EQ(all->body.size(), 2 * kPlyVertexBytes);
  EXPECT_EQ(a.Get("/api/scan/stream?from=1")->body.size(), kPlyVertexBytes);
  auto b = f.client("B");   // another client does not get the stream (it would hold a server thread)
  EXPECT_EQ(b.Get("/api/scan/stream")->status, 403);
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  f.wait_idle();
  EXPECT_EQ(a.Get("/files/scan.ply")->status, 404);
}

// Without the motor board Scan measures the pose, then scans until Stop. The resume route stays for debugging.
TEST(WebServer, ResumeContinuesAStoppedScan) {
  Fixture f;
  auto a = f.client();
  const std::string cfg = (f.dir / "scanner.json").string(), scan_dir = (f.dir / "scan").string(), pose = scan_dir + "/pose.json";
  EXPECT_EQ(post(a, "/api/scan/resume")->status, 409);   // nothing to resume
  std::ofstream(f.dir / "slow") << "1";                   // the fake scan runs until it is stopped
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  for (int i = 0; i < 100 && J(a.Get("/api/status"))["job"]["log"].size() < 2; ++i) std::this_thread::sleep_for(50ms);
  {
    PlyAppender p(f.dir / "scan/scan.ply");   // what the running scan has written so far
    p.append({{{1, 2, 3}, 0.5f, 2, 0, 1.f, 2.f}});
  }
  EXPECT_EQ(post(a, "/api/scan/resume")->status, 409);   // a scan is running
  ASSERT_EQ(post(a, "/api/job/cancel")->status, 200);
  f.wait_idle();
  const int id = J(a.Get("/api/status"))["scan"]["id"];
  std::ofstream(pose) << R"({"ok": true, "turn_deg": 1.5, "rig_from_turntable": {}})";
  fs::remove(f.dir / "slow");
  const json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["pose"]["turn_deg"], 1.5);
  EXPECT_FALSE(st["pose"].contains("rig_from_turntable"));
  ASSERT_EQ(post(a, "/api/scan/resume")->status, 200);
  f.wait_idle();
  EXPECT_EQ(J(a.Get("/api/status"))["scan"]["id"], id);   // the same scan: the viewer keeps its cloud
  EXPECT_NE(f.calls().find(" scan-pose --out " + scan_dir + " --pose " + pose + " --append\n"), std::string::npos);
}

TEST(WebServer, ScanRunsTheFullScanWhenTheMotorIsThere) {
  Fixture f;
  auto a = f.client();
  EXPECT_FALSE(J(a.Get("/api/status"))["motor"].get<bool>());
  std::ofstream(f.dir / "motor") << "";
  EXPECT_TRUE(J(a.Get("/api/status"))["motor"].get<bool>());
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  f.wait_idle();
  const std::string dir = (f.dir / "scan").string();
  // once the scan is over the arm goes home, and the status still says how the scan ended
  const std::string cfg = "--config " + (f.dir / "scanner.json").string();
  const std::string want = cfg + " scan --out " + dir + " --pose " + dir + "/pose.json\n" + cfg + " tilt --home\n";
  for (int i = 0; i < 60 && f.calls() != want; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(f.calls(), want);
  f.wait_idle();
  const json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["job"]["name"], "home");
  EXPECT_EQ(st["last_scan"]["state"], "done");
}

// A failed turn uses no laser or PWM: no `off` run, whose log lines would hide why the turn failed.
TEST(WebServer, FailedTurnDoesNotRunOff) {
  Fixture f;
  auto a = f.client();
  std::ofstream(f.dir / "motor") << "";
  std::ofstream(f.dir / "fail_move") << "";
  ASSERT_EQ(post(a, "/api/pose")->status, 200);
  f.wait_idle();
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["state"], "failed");
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " move 30\n");
}

TEST(WebServer, TiltRunsTheTiltCommand) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(post(a, "/api/tilt", {{"deg", 2}})->status, 409);   // no motor board
  std::ofstream(f.dir / "motor") << "";
  EXPECT_EQ(post(a, "/api/tilt", {{"deg", 0}})->status, 400);
  EXPECT_EQ(post(a, "/api/tilt", {{"deg", 91}})->status, 400);
  EXPECT_EQ(post(a, "/api/tilt", {{"deg", "up"}})->status, 400);
  ASSERT_EQ(post(a, "/api/tilt", {{"deg", -2.5}})->status, 200);
  f.wait_idle();
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["name"], "tilt");
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " tilt -2.5\n");
}

TEST(WebServer, StoppedScanGoesHomeButAllOffDoesNot) {
  for (const char* route : {"/api/job/cancel", "/api/off"}) {
    Fixture f;
    auto a = f.client();
    std::ofstream(f.dir / "motor") << "";
    std::ofstream(f.dir / "slow") << "";
    ASSERT_EQ(post(a, "/api/scan")->status, 200);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    ASSERT_EQ(post(a, route)->status, 200);
    std::this_thread::sleep_for(std::chrono::milliseconds(2500));
    EXPECT_EQ(f.calls().find(" tilt --home\n") != std::string::npos, std::string(route) == "/api/job/cancel") << route << f.calls();
  }
}

TEST(WebServer, HomeRunsTiltHome) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(post(a, "/api/home")->status, 409);   // no motor board
  std::ofstream(f.dir / "motor") << "";
  ASSERT_EQ(post(a, "/api/home")->status, 200);
  f.wait_idle();
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["name"], "home");
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " tilt --home\n");
}

TEST(WebServer, PoseTurnsOneStep) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(post(a, "/api/pose")->status, 409);   // no motor board
  std::ofstream(f.dir / "motor") << "";
  ASSERT_EQ(post(a, "/api/pose")->status, 200);
  f.wait_idle();
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " move 30\n");
}

TEST(WebServer, ScanPosesAndRigForTheMesh) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(a.Get("/files/poses.csv")->status, 404);
  EXPECT_EQ(a.Get("/api/scan/rig")->status, 404);   // no calibration yet
  fs::create_directories(f.dir / "scan");
  std::ofstream(f.dir / "scan/poses.csv") << "frame,turn_deg\n0,1.5\n";
  const auto poses = a.Get("/files/poses.csv");
  ASSERT_EQ(poses->status, 200);
  EXPECT_EQ(poses->body, "frame,turn_deg\n0,1.5\n");
  fs::create_directories(f.dir / "calib");
  std::ofstream(f.dir / "calib/calib.json") << R"({"stereo": {"R": [1,0,0,0,1,0,0,0,1], "T": [-190,0,0], "rms": 0.1},
      "turntable": {"axis_R": [1,0,0,0,1,0,0,0,1], "axis_t": [1,2,3], "dots": []}})";
  const json rig = J(a.Get("/api/scan/rig"));
  EXPECT_EQ(rig["stereo"]["T"], (json{-190, 0, 0}));
  EXPECT_EQ(rig["axis"]["t"], (json{1, 2, 3}));
  EXPECT_EQ(rig["step_deg"], 30);   // a saved scan needs the motor's step
  EXPECT_FALSE(rig.contains("turntable"));   // only what the mesh needs
  std::ofstream(f.dir / "calib/calib.json") << R"({"stereo": {"R": [1,0,0,0,1,0,0,0,1], "T": [-190,0,0]}})";
  EXPECT_EQ(a.Get("/api/scan/rig")->status, 404);   // a calibration without the turntable
}

TEST(WebServer, JobConflictAndCancel) {
  Fixture f;
  auto a = f.client();
  ASSERT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 200);
  std::ofstream(f.dir / "slow") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["state"], "running");
  EXPECT_EQ(post(a, "/api/scan")->status, 409);
  EXPECT_EQ(post(a, "/api/projects", {{"name", "other"}})->status, 409);
  EXPECT_EQ(a.Delete("/api/projects/vase")->status, 409);
  EXPECT_EQ(post(a, "/api/calib/pose")->status, 409);
  ASSERT_EQ(post(a, "/api/job/cancel")->status, 200);
  const json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["job"]["state"], "failed");
  EXPECT_EQ(st["job"]["cancelled"], true);
  const std::string calls = f.calls();
  EXPECT_NE(calls.find(" off\n"), std::string::npos);
  EXPECT_EQ(calls.find("profile"), std::string::npos);
  fs::remove(f.dir / "slow");
}

TEST(WebServer, OffRunsOffOrCancels) {
  Fixture f;
  auto a = f.client();
  ASSERT_EQ(post(a, "/api/off")->status, 200);
  f.wait_idle();
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " off\n");
  EXPECT_EQ(f.server->jobs().status().name, "off");
}

TEST(WebServer, CalibrationFlow) {
  Fixture f;
  auto a = f.client();
  ASSERT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 200);
  EXPECT_EQ(post(a, "/api/calib/run")->status, 400);   // no poses yet
  EXPECT_EQ(post(a, "/api/plane/fit")->status, 400);
  json cs = J(a.Get("/api/calib/state"));
  EXPECT_EQ(cs["poses"], 0);
  EXPECT_EQ(cs["cameras_ok"], false);
  EXPECT_TRUE(cs["report"].is_null());

  ASSERT_EQ(post(a, "/api/calib/pose")->status, 200);
  f.wait_idle();
  EXPECT_EQ(J(a.Get("/api/status"))["project"]["name"], "vase");   // calibration never changes the open project
  const json list = J(a.Get("/api/projects"));
  ASSERT_EQ(list.size(), 2u);
  const std::string calib = list[0]["name"];
  EXPECT_EQ(calib.rfind("calib-", 0), 0u);
  const std::string cdir = (f.dir / "sessions" / calib).string();
  EXPECT_NE(f.calls().find("calib-pair --session " + cdir + "\n"), std::string::npos);
  EXPECT_EQ(f.server->jobs().status().name, "calib-pose");
  fs::create_directories(f.dir / "sessions" / calib / "0001_calib_0");
  ASSERT_EQ(post(a, "/api/projects", {{"name", "other"}})->status, 200);   // the user opens something else
  ASSERT_EQ(post(a, "/api/calib/pose")->status, 200);                       // still the newest calib project
  f.wait_idle();
  EXPECT_EQ(J(a.Get("/api/projects")).size(), 3u);
  fs::create_directories(f.dir / "sessions" / calib / "0002_calib_1");
  EXPECT_EQ(J(a.Get("/api/calib/state"))["poses"], 2);
  // Coverage: the corners of each pose (corners.json) gathered per camera; a pose without the file shows as unknown.
  {
    std::ofstream cj(f.dir / "sessions" / calib / "0002_calib_1" / "corners.json");
    cj << R"({"w":1456,"h":1088,"cam0":{"n":40,"markers":20,"pts":[[100,100],[1400,1000]]},"cam1":{"n":5,"markers":3,"pts":[[700,500]]}})";
  }
  const json cov = J(a.Get("/api/calib/coverage"));
  ASSERT_EQ(cov["poses"].size(), 2u);
  EXPECT_TRUE(cov["poses"][0]["n0"].is_null());
  EXPECT_EQ(cov["poses"][1]["n0"], 40);
  EXPECT_EQ(cov["poses"][1]["n1"], 5);
  EXPECT_EQ(cov["cams"][0]["cells"][0], 1);    // top-left cell
  EXPECT_EQ(cov["cams"][0]["cells"][15], 1);   // bottom-right cell
  EXPECT_EQ(cov["cams"][1]["pts"].size(), 0u);   // 5 corners are fewer than a camera needs: not counted
  EXPECT_DOUBLE_EQ(cov["cams"][0]["coverage"].get<double>(), 2.0 / 16.0);
  EXPECT_TRUE(J(a.Get("/api/calib/report")).is_null());   // no calibration has run

  ASSERT_EQ(post(a, "/api/calib/run")->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("calibrate " + cdir), std::string::npos);
  const auto js = f.server->jobs().status();
  EXPECT_EQ(js.name, "calib-run");
  EXPECT_EQ(js.state, JobState::Failed);
  EXPECT_EQ(*js.exit_code, 4);
  EXPECT_FALSE(js.cancelled);

  // Turntable calibration needs the camera calibration first; with one it starts the job.
  EXPECT_EQ(post(a, "/api/turntable/calib")->status, 400);
  // Start over: a fresh, empty calibration project becomes the newest one.
  EXPECT_EQ(post(a, "/api/calib/new", {{"kind", "bogus"}})->status, 400);
  auto r = post(a, "/api/calib/new", {{"kind", "calib"}});
  ASSERT_EQ(r->status, 200);
  const std::string fresh = J(r)["name"];
  EXPECT_NE(fresh, calib);
  EXPECT_EQ(J(a.Get("/api/calib/state"))["poses"], 0);
  ASSERT_EQ(post(a, "/api/calib/pose")->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("calib-pair --session " + (f.dir / "sessions" / fresh).string()), std::string::npos);
  EXPECT_EQ(J(a.Get("/api/status"))["project"]["name"], "other");

  ASSERT_EQ(post(a, "/api/plane/position")->status, 200);
  f.wait_idle();
  const std::string plane = *Projects(f.dir / "sessions").latest_of_kind("plane");
  const std::string pdir = (f.dir / "sessions" / plane).string();
  EXPECT_NE(f.calls().find("stop-set --step 0 --session " + pdir + "\n"), std::string::npos);
  EXPECT_EQ(f.server->jobs().status().name, "plane-position");
  fs::create_directories(f.dir / "sessions" / plane / "0001_laser_on_step000_0");
  ASSERT_EQ(post(a, "/api/plane/position")->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("stop-set --step 1 --session " + pdir + "\n"), std::string::npos);
  EXPECT_EQ(J(a.Get("/api/calib/state"))["plane_positions"], 1);
  ASSERT_EQ(post(a, "/api/plane/fit")->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("fit-plane " + pdir), std::string::npos);
  EXPECT_EQ(f.server->jobs().status().name, "plane-fit");
  ASSERT_EQ(post(a, "/api/calib/new", {{"kind", "plane"}})->status, 200);
  EXPECT_EQ(J(a.Get("/api/calib/state"))["plane_positions"], 0);
  EXPECT_EQ(J(a.Get("/api/status"))["project"]["name"], "other");
}

TEST(WebServer, PayloadLimitAndJsonErrors) {
  Fixture f;
  auto a = f.client();
  auto r = a.Post("/api/projects", std::string(1024 * 1024, 'x'), "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 413);
  r = a.Get("/api/nope");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 404);
  EXPECT_EQ(J(r)["error"], "not found");
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["cancelled"], false);
}

TEST(WebServer, FailedCaptureRunsOff) {
  Fixture f;
  auto a = f.client();
  ASSERT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 200);
  std::ofstream(f.dir / "fail_stop_set") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  f.wait_idle();
  const std::string calls = f.calls();
  EXPECT_NE(calls.find(" off\n"), std::string::npos);
  EXPECT_EQ(calls.find("profile"), std::string::npos);
  EXPECT_FALSE(J(a.Get("/api/status"))["job"]["cancelled"]);
}

TEST(WebServer, StopsFilesAndExport) {
  Fixture f;
  auto a = f.client();
  ASSERT_EQ(post(a, "/api/projects", {{"name", "vase"}})->status, 200);
  const fs::path prof = f.dir / "sessions/vase/profiles";
  fs::create_directories(prof);
  write_ply(prof / "step000.ply", {{cv::Vec3f(1, 2, 3), 1.0f, 2}});
  write_ply(prof / "step001.ply", {{cv::Vec3f(4, 5, 6), 1.0f, 1}});
  EXPECT_EQ(J(a.Get("/api/projects/vase/stops")),
            (json{"/files/vase/profiles/step000.ply", "/files/vase/profiles/step001.ply"}));
  EXPECT_EQ(a.Get("/api/projects/..%2Fx/stops")->status, 404);   // decoded path has a slash: no route
  EXPECT_EQ(a.Get("/api/projects/../stops")->status, 400);
  EXPECT_EQ(a.Get("/api/projects/a.b/stops")->status, 400);

  auto plain = f.client("");
  auto r = plain.Get("/files/vase/profiles/step000.ply");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(r->body, slurp(prof / "step000.ply"));
  EXPECT_EQ(plain.Get("/files/vase/profiles/step009.ply")->status, 404);
  EXPECT_EQ(plain.Get("/files/vase/session.json")->status, 404);
  EXPECT_EQ(plain.Get("/files/../sessions/vase/profiles/step000.ply")->status, 404);

  r = plain.Get("/api/export?project=vase&format=xyz");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(r->body, "1.0000 2.0000 3.0000\n4.0000 5.0000 6.0000\n");
  EXPECT_EQ(r->get_header_value("Content-Disposition"), "attachment; filename=\"vase.xyz\"");
  r = plain.Get("/api/export?project=vase&format=ply");
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(r->body.rfind("ply\n", 0), 0u);
  EXPECT_EQ(plain.Get("/api/export?project=vase&format=stl")->status, 400);
  EXPECT_EQ(plain.Get("/api/export?project=..&format=ply")->status, 400);
  EXPECT_EQ(plain.Get("/api/export?project=nope&format=ply")->status, 404);
}

TEST(WebServer, StaticFilesConfigAndSystem) {
  Fixture f;
  auto a = f.client();
  auto r = a.Get("/");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(r->body, "<html>scanner</html>");
  r = a.Get("/three/build/three.module.js");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(r->body, "export const R = 111;");
  EXPECT_EQ(a.Get("/three/../scanner.json")->status, 404);

  EXPECT_EQ(J(a.Get("/api/config"))["capture"]["frames_per_set"], 4);
  const json sys = J(a.Get("/api/system"));
  for (const char* k : {"model", "serial", "hostname", "image", "base", "kernel", "scanner", "libcamera", "opencv", "libgpiod"})
    EXPECT_TRUE(sys[k].is_string()) << k;
  EXPECT_TRUE(sys.contains("ram_gb"));
  EXPECT_EQ(sys["image"], "unknown");
  EXPECT_EQ(post(a, "/api/power", {{"action", "explode"}})->status, 400);
  ASSERT_EQ(post(a, "/api/hwcheck")->status, 200);
  f.wait_idle();
  EXPECT_EQ(f.server->jobs().status().name, "hwcheck");
}

TEST(WebServer, HostAllowed) {
  EXPECT_TRUE(host_allowed("127.0.0.1:8080", "scanner3d"));
  EXPECT_TRUE(host_allowed("192.168.1.23", "scanner3d"));
  EXPECT_TRUE(host_allowed("[::1]:80", "scanner3d"));
  EXPECT_TRUE(host_allowed("localhost:80", "scanner3d"));
  EXPECT_TRUE(host_allowed("LocalHost", "scanner3d"));
  EXPECT_TRUE(host_allowed("scanner3d", "scanner3d"));
  EXPECT_TRUE(host_allowed("Scanner3D.local:80", "scanner3d"));
  EXPECT_FALSE(host_allowed("evil.example", "scanner3d"));
  EXPECT_FALSE(host_allowed("scanner3d.local.evil.example", "scanner3d"));
  EXPECT_FALSE(host_allowed("", "scanner3d"));
  EXPECT_FALSE(host_allowed("[nonsense]", "scanner3d"));
  EXPECT_FALSE(host_allowed("anything", ""));
}

TEST(WebServer, RejectsForeignHostHeader) {
  Fixture f;
  httplib::Client c("127.0.0.1", f.port);
  c.set_default_headers({{"X-Client-Id", "A"}, {"Host", "rebind.evil.example"}});
  auto r = c.Get("/api/status");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 403);
  EXPECT_EQ(J(r)["error"], "unexpected Host header");
  r = c.Post("/api/off", "{}", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 403);
  EXPECT_FALSE(f.server->jobs().running());
  EXPECT_TRUE(J(f.client("B").Get("/api/status"))["owner"]);   // the rejected client never became owner
}

TEST(WebServer, NetworkRoutes) {
  Fixture f;
  auto a = f.client();
  auto r = a.Get("/api/network");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(J(r), (json{{"lan", nullptr}, {"wifi", nullptr}, {"via", nullptr}}));   // fake: no devices
  r = a.Post("/api/wifi/connect", R"({"password": "password1"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 400);
  EXPECT_EQ(J(r)["error"], "missing string field 'ssid'");
  r = a.Post("/api/wifi/connect", R"({"ssid": "Home", "password": "password1"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 409);   // no Wi-Fi device
  r = a.Post("/api/wifi/country", R"({"code": "de"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_NE(f.calls().find("nonint do_wifi_country DE"), std::string::npos);
  r = a.Post("/api/wifi/forget", R"({"name": "Home"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 404);
  auto b = f.client("B");   // another browser holds no lock
  r = b.Get("/api/network");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 403);
}

TEST(WebServer, SettingsRoutes) {
  Fixture f;
  auto a = f.client();
  json j = J(a.Get("/api/settings"));
  EXPECT_EQ(j["mode"], "auto");
  EXPECT_TRUE(j["name"].is_string());
  auto r = a.Post("/api/settings", R"({"mode": "detailed", "export_format": "xyz"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(J(a.Get("/api/settings"))["export_format"], "xyz");
  r = a.Post("/api/settings", R"({"mode": "turbo"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 400);
  EXPECT_TRUE(fs::exists(f.dir / "settings.json"));
}

TEST(WebServer, RenameAcceptsNewHostName) {
  Fixture f;
  httplib::Client c("127.0.0.1", f.port);
  c.set_default_headers({{"X-Client-Id", "A"}, {"Host", "lab2.local"}});
  auto r = c.Get("/api/status");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 403);
  r = f.client().Post("/api/scanner/name", R"({"name": "Lab2"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(J(r)["name"], "lab2");
  EXPECT_NE(f.calls().find("set-hostname lab2"), std::string::npos);
  r = c.Get("/api/status");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  r = f.client().Post("/api/scanner/name", R"({"name": "bad name"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 400);
}

TEST(WebServer, StorageListsProjectsBySize) {
  Fixture f;
  auto a = f.client();
  ASSERT_EQ(a.Post("/api/projects", R"({"name": "small"})", "application/json")->status, 200);
  ASSERT_EQ(a.Post("/api/projects", R"({"name": "big"})", "application/json")->status, 200);
  std::ofstream(f.dir / "sessions/big/blob.bin") << std::string(100000, 'x');
  const json j = J(a.Get("/api/storage"));
  EXPECT_GT(j["total_bytes"].get<double>(), 0);
  EXPECT_GE(j["total_bytes"].get<double>(), j["free_bytes"].get<double>());
  ASSERT_EQ(j["projects"].size(), 2u);
  EXPECT_EQ(j["projects"][0]["name"], "big");
  EXPECT_GE(j["projects"][0]["bytes"].get<double>(), 100000);
  EXPECT_EQ(j["projects"][1]["kind"], "scan");
}

TEST(WebServer, UpdateUploadVerifyAndLaunch) {
  Fixture f;
  auto a = f.client();
  json u = J(a.Get("/api/update"));
  EXPECT_FALSE(u["version"].get<std::string>().empty());
  EXPECT_EQ(u["installing"], false);
  EXPECT_TRUE(u["last"].is_null());
  auto r = a.Post("/api/update", "", "application/octet-stream");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 400);
  r = a.Post("/api/update", std::string(200000, 'B'), "application/octet-stream");   // bigger than 64 KiB is fine here
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 400);
  EXPECT_EQ(J(r)["error"], "signature check failed: not an official scanner update");
  EXPECT_FALSE(fs::exists(f.dir / "updates/upload.update"));
  EXPECT_EQ(f.calls().find("launch"), std::string::npos);
  r = a.Post("/api/update", "xxGOODxx", "application/octet-stream");   // older versions always allowed
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(J(r)["version"], "9.9.9");
  EXPECT_NE(f.calls().find("launch " + f.dir.string() + "/fake_updater.sh install " + f.dir.string() +
                           "/updates/upload.update --allow-older"), std::string::npos);
  std::ofstream(f.dir / "installing") << "";
  r = a.Post("/api/update", "GOOD", "application/octet-stream");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 409);
  fs::create_directories(f.dir / "update-state");
  std::ofstream(f.dir / "update-state/result.json") << R"({"ok": true, "version": "9.9.9"})";
  std::ofstream(f.dir / "update-state/update.log") << "installing scanner 9.9.9\ndone\n";
  r = a.Post("/api/off", "{}", "application/json");   // all outputs off stays allowed during an install
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  f.wait_idle();
  r = a.Post("/api/projects", R"({"name": "during"})", "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 409);
  u = J(a.Get("/api/update"));
  EXPECT_EQ(u["installing"], true);
  EXPECT_EQ(u["last"]["version"], "9.9.9");
  EXPECT_NE(u["log"].get<std::string>().find("done"), std::string::npos);
}

TEST(WebServer, BodyLimitExceptUpdate) {
  Fixture f;
  auto a = f.client();
  auto b = f.client("B");   // not the owner: its update body is refused before it is read
  ASSERT_TRUE(a.Get("/api/status"));
  auto rb = b.Post("/api/update", std::string(200000, 'G'), "application/octet-stream");
  ASSERT_TRUE(rb);
  EXPECT_EQ(rb->status, 403);
  auto r = a.Post("/api/settings", std::string(70 * 1024, ' '), "application/json");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 413);
  EXPECT_EQ(J(r)["error"], "request body too large");
}

TEST(WebServer, PreviewStartSettingsViewStop) {
  Fixture f;
  auto a = f.client();
  std::ofstream(f.dir / "slow");
  auto r = post(a, "/api/preview/settings", {{"gain", 2}});
  EXPECT_EQ(r->status, 409);   // not running
  r = post(a, "/api/preview/start", {{"exp_us", 3000}, {"gain", 2}});
  ASSERT_EQ(r->status, 200) << r->body;
  EXPECT_EQ(f.server->jobs().status().name, "preview");
  for (int i = 0; i < 100 && f.calls().find("preview") == std::string::npos; ++i) std::this_thread::sleep_for(20ms);
  EXPECT_NE(f.calls().find("preview --dir " + (f.dir / "preview").string() + " --exp-us 3000 --gain 2 --save-dir " +
                           (f.dir / "frames").string()), std::string::npos) << f.calls();
  EXPECT_EQ(J(r = post(a, "/api/scan"))["error"], "a job is running");
  json c = json::parse(slurp(f.dir / "preview/control.json"));
  EXPECT_EQ(c["exp_us"], 3000);
  EXPECT_EQ(c["save"], 0);

  r = post(a, "/api/preview/settings", {{"exp_us", 800}});
  ASSERT_EQ(r->status, 200) << r->body;
  r = post(a, "/api/preview/settings", {{"save", true}});
  ASSERT_EQ(r->status, 200);
  c = json::parse(slurp(f.dir / "preview/control.json"));
  EXPECT_EQ(c["exp_us"], 800);   // kept from the previous call
  EXPECT_EQ(c["gain"], 2);
  EXPECT_EQ(c["save"], 1);
  EXPECT_EQ(post(a, "/api/preview/settings", {{"gain", 99}})->status, 400);

  EXPECT_EQ(a.Get("/api/preview/view?cam=0")->status, 404);   // nothing yet
  EXPECT_EQ(a.Get("/api/preview/view?cam=2")->status, 400);
  std::ofstream(f.dir / "preview/cam1.jpg") << "\xFF\xD8jpeg";
  fs::last_write_time(f.dir / "preview/alive", fs::file_time_type::clock::now() - 1h);
  r = a.Get("/api/preview/view?cam=1");
  ASSERT_EQ(r->status, 200);
  EXPECT_EQ(r->get_header_value("Content-Type"), "image/jpeg");
  EXPECT_EQ(r->body, "\xFF\xD8jpeg");
  EXPECT_LT(fs::file_time_type::clock::now() - fs::last_write_time(f.dir / "preview/alive"), 1min);   // kept alive

  std::ofstream(f.dir / "preview/stats.json") << R"({"cams": [null, null], "dt_us": 12.5})";
  const json st = J(a.Get("/api/preview/stats"));
  EXPECT_TRUE(st["running"].get<bool>());
  EXPECT_EQ(st["stats"]["dt_us"], 12.5);

  auto b = f.client("B");
  EXPECT_EQ(post(b, "/api/preview/stop")->status, 403);   // not the owner
  ASSERT_EQ(post(a, "/api/preview/stop")->status, 200);
  EXPECT_FALSE(f.server->jobs().running());
  EXPECT_TRUE(f.server->jobs().status().cancelled);
  EXPECT_FALSE(J(a.Get("/api/preview/stats"))["running"].get<bool>());
}

TEST(WebServer, PreviewSavedFileDownload) {
  Fixture f;
  auto a = f.client();
  fs::create_directories(f.dir / "frames");
  std::ofstream(f.dir / "frames/20261214-101500-042_cam0.png") << "PNGDATA";
  auto r = a.Get("/api/preview/file?name=20261214-101500-042_cam0.png");
  ASSERT_EQ(r->status, 200);
  EXPECT_EQ(r->body, "PNGDATA");
  EXPECT_NE(r->get_header_value("Content-Disposition").find("attachment"), std::string::npos);
  EXPECT_EQ(a.Get("/api/preview/file?name=20261214-101500-042_cam1.png")->status, 404);
  EXPECT_EQ(a.Get("/api/preview/file?name=../scanner.json")->status, 400);
  EXPECT_EQ(a.Get("/api/preview/file?name=20261214-101500-042_cam2.png")->status, 400);
}

TEST(WebServer, PreviewNeedsBench) {
  Fixture f;
  auto a = f.client();
  EXPECT_TRUE(J(a.Get("/api/status"))["bench"].get<bool>());   // default on (prototypes)
}

TEST(WebServer, PreviewRoutesOffWithoutBench) {
  char t[] = "/tmp/scanner_web_nobench_XXXXXX";
  const fs::path dir = mkdtemp(t);
  ServerOptions o;
  o.cfg.web.bench = false;
  o.cfg.capture.sessions_dir = (dir / "sessions").string();
  o.config_path = dir / "scanner.json";
  o.cli = "/bin/false";
  o.web_root = dir / "www";
  o.three_root = dir / "three";
  o.settings_path = dir / "settings.json";
  o.preview_dir = dir / "preview";
  o.update_active = {};
  Server server(o);
  const int port = server.bind_to_any_port("127.0.0.1");
  std::thread th([&] { server.listen_after_bind(); });
  httplib::Client c("127.0.0.1", port);
  c.set_default_headers({{"X-Client-Id", "A"}});
  for (int i = 0; i < 200 && !c.Get("/api/status"); ++i) std::this_thread::sleep_for(10ms);
  EXPECT_FALSE(J(c.Get("/api/status"))["bench"].get<bool>());
  EXPECT_EQ(post(c, "/api/preview/start")->status, 404);
  EXPECT_EQ(c.Get("/api/preview/view?cam=0")->status, 404);
  EXPECT_EQ(c.Get("/api/preview/stats")->status, 404);
  EXPECT_FALSE(fs::exists(dir / "preview"));
  server.stop();
  th.join();
  std::error_code ec;
  fs::remove_all(dir, ec);
}
