#include <gtest/gtest.h>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <thread>
#include <unistd.h>
#include <arpa/inet.h>
#include <sys/socket.h>
#include <httplib.h>
#include <nlohmann/json.hpp>
#include "calib/calib_file.hpp"
#include "calib/calib_checks.hpp"
#include "calib/cameras_moved.hpp"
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
// While the file `slow` exists, the fake CLI's scan and preview wait (until it is removed, or SIGTERM).
struct Fixture {
  fs::path dir;
  std::unique_ptr<Server> server;
  std::thread thread;
  int port = 0;
  explicit Fixture(std::chrono::milliseconds lock_timeout = 10s, const std::function<void(ServerOptions&)>& change = {}) {
    char t[] = "/tmp/scanner_web_srv_XXXXXX";
    dir = mkdtemp(t);
    fs::create_directories(dir / "www");
    std::ofstream(dir / "www/index.html") << "<html>scanner</html>";
    fs::create_directories(dir / "three/build");
    std::ofstream(dir / "three/build/three.module.js") << "export const R = 111;";
    std::ofstream(dir / "scanner.json") << R"({"capture": {"fps": 7}})";
    const fs::path cli = dir / "fake_cli.sh";
    std::ofstream(cli) << "#!/bin/sh\n"
                          "echo \"$*\" >> '" << (dir / "calls.txt").string() << "'\n"
                          "echo \"fake $3\"\n"
                          "if [ \"$3\" = preview ] || [ \"$3\" = scan ] || [ \"$3\" = scan-pose ] || [ \"$3\" = turntable-calib ]; then\n"
                          "  trap 'echo terminated; exit 143' TERM\n"
                          "  while [ -f '" << (dir / "slow").string() << "' ]; do sleep 0.05; done\n"
                          "fi\n"
                          "if [ \"$3\" = pose ]; then\n"
                          "  for a; do out=$a; done\n"
                          "  case \"$out\" in *.json) echo '{\"ok\": false}' > \"$out\";; esac\n"
                          "  if [ -f '" << (dir / "fail_pose").string() << "' ]; then echo 'pose failed' >&2; exit 1; fi\n"
                          "  case \"$out\" in *.json) echo '{\"ok\": true, \"turn_deg\": 1.5, \"rig_from_turntable\": {}}' > \"$out\";; esac\n"
                          "fi\n"
                          "if [ \"$3\" = mesh ]; then\n"
                          "  trap 'echo terminated; exit 143' TERM\n"
                          "  while [ -f '" << (dir / "slow_mesh").string() << "' ]; do sleep 0.05; done\n"
                          "  if [ -f '" << (dir / "fail_mesh").string() << "' ]; then echo 'no memory' >&2; exit 1; fi\n"
                          "  printf 'MESH %s' \"$8\" > \"$7\"\n"
                          "fi\n"
                          "if [ \"$3\" = move ] && [ -f '" << (dir / "fail_move").string() << "' ]; then exit 1; fi\n"
                          "if [ \"$3\" = calibrate ]; then echo 'calib failed' >&2; exit 4; fi\n"
                          "if { [ \"$3\" = scan ] || [ \"$3\" = scan-pose ]; } && [ -f '" << (dir / "fail_scan").string() << "' ]; then exit 1; fi\n"
                          "exit 0\n";
    fs::permissions(cli, fs::perms::owner_all);
    const fs::path cad = dir / "fake_cad.sh";
    std::ofstream(cad) << "#!/bin/sh\n"
                          "echo \"cad $*\" >> '" << (dir / "calls.txt").string() << "'\n"
                          "while [ -f '" << (dir / "slow_cad").string() << "' ]; do sleep 0.05; done\n"
                          "if [ -f '" << (dir / "fail_cad").string() << "' ]; then echo 'The side walls are not round'; exit 1; fi\n"
                          "if [ -f '" << (dir / "crash_cad").string() << "' ]; then echo 'cad: measuring'; exit 9; fi\n"
                          "echo STEP > \"$2/cad.step\"; echo VIEW > \"$2/cad.bin\"; echo '{\"diameter\": 54}' > \"$2/cad.json\"\n";
    fs::permissions(cad, fs::perms::owner_all);
    ServerOptions o;
    o.cad = cad.string();
    o.cfg.capture.sessions_dir = (dir / "sessions").string();
    o.cfg.capture.calib_dir = (dir / "calib").string();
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
    if (change) change(o);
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
  Projects folders() const { return Projects(dir / "sessions"); }
};
// The answer to a request of which only the head is sent: what the server says before it has read any of the body.
std::string answer_to_head(int port, const std::string& client, const std::string& path, size_t body_bytes) {
  const int fd = ::socket(AF_INET, SOCK_STREAM, 0);
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_port = htons(uint16_t(port));
  inet_pton(AF_INET, "127.0.0.1", &to.sin_addr);
  const timeval wait{5, 0};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &wait, sizeof wait);
  std::string got;
  const std::string head = "POST " + path + " HTTP/1.1\r\nHost: 127.0.0.1\r\nX-Client-Id: " + client + "\r\nContent-Length: " + std::to_string(body_bytes) + "\r\n\r\n";
  if (::connect(fd, reinterpret_cast<const sockaddr*>(&to), sizeof to) == 0 && ::send(fd, head.data(), head.size(), 0) == ssize_t(head.size())) {
    char buf[1024];
    for (ssize_t n; got.find('}') == std::string::npos && (n = ::recv(fd, buf, sizeof buf, 0)) > 0;) got.append(buf, size_t(n));
  }
  ::close(fd);
  return got;
}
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

  j = J(b.Get("/api/status"));
  EXPECT_FALSE(j["owner"]);
  EXPECT_EQ(j["in_use"]["ip"], "127.0.0.1");
  EXPECT_EQ(j["in_use"]["agent"], "Chrome on macOS");
  EXPECT_TRUE(j["in_use"]["since"].is_string());
  EXPECT_EQ(j["job"]["state"], "idle");
  EXPECT_TRUE(j["calib"].is_null());

  EXPECT_EQ(none.Get("/api/status")->status, 400);
  EXPECT_EQ(b.Get("/api/storage")->status, 403);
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

// A full scan ends by itself, so it does not need its page: a closed laptop must not cost ten minutes of scanning.
TEST(WebServer, AFullScanGoesOnWithoutItsPage) {
  Fixture f(300ms);
  auto a = f.client("A"), b = f.client("B");
  std::ofstream(f.dir / "motor") << "";
  std::ofstream(f.dir / "slow") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  std::this_thread::sleep_for(1500ms);
  EXPECT_TRUE(f.server->jobs().running());
  EXPECT_EQ(f.calls().find(" off\n"), std::string::npos);
  EXPECT_TRUE(J(b.Get("/api/status"))["owner"]);   // whoever opens the page next takes it over ...
  ASSERT_EQ(post(b, "/api/job/cancel")->status, 200);   // ... and can stop it
  EXPECT_FALSE(f.server->jobs().running());
  fs::remove(f.dir / "slow");
}

// The turntable calibration too: a phone that locked its screen cost it twice in one night.
TEST(WebServer, TheTurntableCalibrationGoesOnWithoutItsPage) {
  Fixture f(300ms);
  auto a = f.client("A"), b = f.client("B");
  fs::create_directories(f.dir / "calib");
  fs::copy_file(fs::path(SCANNER_TEST_DATA) / "turntable/calib.json", f.dir / "calib/calib.json");
  std::ofstream(f.dir / "slow") << "";
  const auto started = post(a, "/api/turntable/calib");
  ASSERT_EQ(started->status, 200) << started->body;
  std::this_thread::sleep_for(1500ms);
  EXPECT_TRUE(f.server->jobs().running());
  const json st = J(b.Get("/api/status"));
  EXPECT_TRUE(st["owner"]);   // whoever opens the page next takes it over ...
  EXPECT_EQ(st["job"]["name"], "calib-turntable");
  ASSERT_EQ(post(b, "/api/job/cancel")->status, 200);   // ... and can stop it
  EXPECT_FALSE(f.server->jobs().running());
  EXPECT_TRUE(f.server->jobs().status().cancelled);
  fs::remove(f.dir / "slow");
}

TEST(WebServer, AMoveIsStoppedWhenThePageIsGone) {
  Fixture f(300ms);
  auto a = f.client("A");
  std::ofstream(f.dir / "slow") << "";
  ASSERT_EQ(post(a, "/api/preview/start")->status, 200);
  for (int i = 0; i < 300 && f.server->jobs().running(); ++i) std::this_thread::sleep_for(10ms);
  EXPECT_FALSE(f.server->jobs().running());
  EXPECT_TRUE(f.server->jobs().status().cancelled);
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

TEST(WebServer, StatusShowsTheDiscsPose) {
  Fixture f;
  auto a = f.client();
  EXPECT_TRUE(J(a.Get("/api/status"))["pose"].is_null());
  fs::create_directories(f.dir / "scan");
  std::ofstream(f.dir / "scan/pose.json") << R"({"ok": true, "turn_deg": 1.5, "rig_from_turntable": {}})";
  const json pose = J(a.Get("/api/status"))["pose"];
  EXPECT_EQ(pose["turn_deg"], 1.5);
  EXPECT_FALSE(pose.contains("rig_from_turntable"));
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
  std::this_thread::sleep_for(1500ms);   // the arm did not tilt: it stays where it is
  EXPECT_EQ(f.calls(), "--config " + (f.dir / "scanner.json").string() + " scan --out " + dir + " --pose " + dir + "/pose.json\n");
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["name"], "scan");
}

const auto kTilts = [](ServerOptions& o) { o.cfg.motor.scan_tilts_deg = {15}; };
void save_tilt_calib(const fs::path& dir, bool tilt = true) {
  CalibFile c;
  c.model.cam0.K = c.model.cam1.K = cv::Matx33d(1800, 0, 700, 0, 1800, 500, 0, 0, 1);
  c.model.cam0.size = c.model.cam1.size = {1456, 1088};
  c.turntable = TurntableCalib{};
  c.turntable->table.dots.resize(72);
  c.turntable->disc_on_axis = Rigid{};
  if (tilt) c.turntable->tilt_axis = TiltAxis{};
  save_calib(dir / "calib/calib.json", c);
}

// The angles are chosen for every scan; the calibration is not asked again for new ones.
TEST(WebServer, TheTiltAnglesComeWithTheScan) {
  Fixture f(10s, kTilts);
  auto a = f.client();
  std::ofstream(f.dir / "motor") << "";
  EXPECT_EQ(post(a, "/api/scan", {{"tilts", {20}}})->status, 409);   // no tilt calibration
  EXPECT_EQ(f.calls(), "");
  save_tilt_calib(f.dir);
  const json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["calib"]["tilt"], true);
  EXPECT_EQ(st["tilt"], (json{{"min_deg", -30}, {"max_deg", 30}, {"scan_deg", {15}}}));
  for (const json& bad : {json{31}, json{2}, json{"a"}, json{5, 6, 7, 8, 9}, json(7)}) EXPECT_EQ(post(a, "/api/scan", {{"tilts", bad}})->status, 400) << bad;
  ASSERT_EQ(post(a, "/api/scan", {{"tilts", {20, -12.5}}})->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("pose.json --tilts=20,-12.5\n"), std::string::npos) << f.calls();
  for (int i = 0; i < 60 && f.calls().find("tilt --home") == std::string::npos; ++i) std::this_thread::sleep_for(50ms);
  f.wait_idle();
  ASSERT_EQ(post(a, "/api/scan", {{"tilts", json::array()}})->status, 200);   // none, though the settings have one
  f.wait_idle();
  EXPECT_NE(f.calls().find("pose.json --tilts=0\n"), std::string::npos) << f.calls();
  EXPECT_EQ(f.calls().find("--save-lines"), std::string::npos);
  ASSERT_EQ(post(a, "/api/scan", {{"tilts", json::array()}, {"save_lines", true}})->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("pose.json --tilts=0 --save-lines\n"), std::string::npos) << f.calls();
}

TEST(WebServer, AScanWithTiltGoesHome) {
  Fixture f(10s, kTilts);
  auto a = f.client();
  save_tilt_calib(f.dir);
  std::ofstream(f.dir / "motor") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  f.wait_idle();
  const std::string dir = (f.dir / "scan").string();
  // once the scan is over the arm goes home, and the status still says how the scan ended
  const std::string cfg = "--config " + (f.dir / "scanner.json").string();
  const std::string want = cfg + " scan --out " + dir + " --pose " + dir + "/pose.json --tilts=15\n" + cfg + " tilt --home\n";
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

TEST(WebServer, StoppedScanWithTiltGoesHomeButAllOffDoesNot) {
  for (const char* route : {"/api/job/cancel", "/api/off"}) {
    Fixture f(10s, kTilts);
    auto a = f.client();
    save_tilt_calib(f.dir);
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
  EXPECT_FALSE(rig.contains("scan_s"));      // a scan without its time
  std::ofstream(f.dir / "scan/scan_time.json") << "{\"seconds\": 492.5}\n";
  EXPECT_EQ(J(a.Get("/api/scan/rig"))["scan_s"], 492.5);
  std::ofstream(f.dir / "scan/scan_time.json") << "{\"sec";
  EXPECT_EQ(a.Get("/api/scan/rig")->status, 200);
  std::ofstream(f.dir / "calib/calib.json") << R"({"stereo": {"R": [1,0,0,0,1,0,0,0,1], "T": [-190,0,0]}})";
  EXPECT_EQ(a.Get("/api/scan/rig")->status, 404);   // a calibration without the turntable
}

TEST(WebServer, JobConflictAndCancel) {
  Fixture f;
  auto a = f.client();
  f.folders().create("vase", Config{});
  std::ofstream(f.dir / "slow") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["state"], "running");
  EXPECT_EQ(post(a, "/api/scan")->status, 409);
  EXPECT_EQ(a.Delete("/api/projects/vase")->status, 409);
  EXPECT_EQ(post(a, "/api/calib/pose")->status, 409);
  ASSERT_EQ(post(a, "/api/job/cancel")->status, 200);
  const json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["job"]["state"], "failed");
  EXPECT_EQ(st["job"]["cancelled"], true);
  const std::string calls = f.calls();
  EXPECT_NE(calls.find(" off\n"), std::string::npos);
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
  EXPECT_EQ(post(a, "/api/calib/run")->status, 400);   // no poses yet
  json cs = J(a.Get("/api/calib/state"));
  EXPECT_EQ(cs["poses"], 0);
  EXPECT_EQ(cs["cameras_ok"], false);
  EXPECT_TRUE(cs["report"].is_null());

  ASSERT_EQ(post(a, "/api/calib/pose")->status, 200);
  f.wait_idle();
  ASSERT_EQ(f.folders().list().size(), 1u);
  const std::string calib = f.folders().list()[0].name;
  EXPECT_EQ(calib.rfind("calib-", 0), 0u);
  const std::string cdir = (f.dir / "sessions" / calib).string();
  EXPECT_NE(f.calls().find("calib-pair --session " + cdir + "\n"), std::string::npos);
  EXPECT_EQ(f.server->jobs().status().name, "calib-pose");
  fs::create_directories(f.dir / "sessions" / calib / "0001_calib_0");
  ASSERT_EQ(post(a, "/api/calib/pose")->status, 200);   // the next pose goes into the same folder
  f.wait_idle();
  EXPECT_EQ(f.folders().list().size(), 1u);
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
  for (const char* broken : {R"({"w":1456,"h":1088,"cam0":{"n":40,"pts":[[100]]},"cam1":[]})", "{\"w\": 14", "[]"}) {   // a damaged file: that pose is unknown, the others stay
    std::ofstream(f.dir / "sessions" / calib / "0001_calib_0" / "corners.json") << broken;
    const auto r = a.Get("/api/calib/coverage");
    ASSERT_EQ(r->status, 200) << broken << r->body;
    EXPECT_TRUE(J(r)["poses"][0]["n0"].is_null()) << broken;
    EXPECT_EQ(J(r)["cams"][0]["pts"].size(), 2u) << broken;
  }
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
  // Start over: the poses go into a fresh, empty folder from now on.
  auto r = post(a, "/api/calib/new");
  ASSERT_EQ(r->status, 200);
  const std::string fresh = J(r)["name"];
  EXPECT_NE(fresh, calib);
  EXPECT_EQ(J(a.Get("/api/calib/state"))["poses"], 0);
  ASSERT_EQ(post(a, "/api/calib/pose")->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find("calib-pair --session " + (f.dir / "sessions" / fresh).string()), std::string::npos);
}

TEST(WebServer, JsonErrors) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(a.Post("/api/tilt", "not json", "application/json")->status, 400);
  EXPECT_EQ(a.Post("/api/tilt", "[1]", "application/json")->status, 400);
  const auto r = a.Get("/api/nope");
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 404);
  EXPECT_EQ(J(r)["error"], "not found");
  EXPECT_EQ(J(a.Get("/api/status"))["job"]["cancelled"], false);
}

TEST(WebServer, FailedCaptureRunsOff) {
  Fixture f;
  auto a = f.client();
  std::ofstream(f.dir / "fail_scan") << "";
  ASSERT_EQ(post(a, "/api/scan")->status, 200);
  f.wait_idle();
  EXPECT_NE(f.calls().find(" off\n"), std::string::npos);
  EXPECT_FALSE(J(a.Get("/api/status"))["job"]["cancelled"]);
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

  EXPECT_EQ(J(a.Get("/api/config"))["capture"]["fps"], 7);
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

TEST(WebServer, ScannerNameIsTheHostName) {
  Fixture f;
  char host[256] = {0};
  ::gethostname(host, sizeof host - 1);
  EXPECT_EQ(J(f.client().Get("/api/scanner/name")), (json{{"name", host}}));
}

TEST(WebServer, StoredFoldersAreListedBySizeAndCanBeDeleted) {
  Fixture f;
  auto a = f.client();
  f.folders().create("small", Config{});
  f.folders().create("big", Config{});
  std::ofstream(f.dir / "sessions/big/blob.bin") << std::string(100000, 'x');
  const json j = J(a.Get("/api/storage"));
  EXPECT_GT(j["total_bytes"].get<double>(), 0);
  EXPECT_GE(j["total_bytes"].get<double>(), j["free_bytes"].get<double>());
  ASSERT_EQ(j["projects"].size(), 2u);
  EXPECT_EQ(j["projects"][0]["name"], "big");
  EXPECT_GE(j["projects"][0]["bytes"].get<double>(), 100000);
  EXPECT_EQ(j["projects"][1]["kind"], "scan");
  EXPECT_EQ(a.Delete("/api/projects/big")->status, 200);
  EXPECT_FALSE(fs::exists(f.dir / "sessions/big"));
  EXPECT_EQ(a.Delete("/api/projects/big")->status, 404);
  EXPECT_EQ(a.Delete("/api/projects/bad.name")->status, 400);
  EXPECT_EQ(J(a.Get("/api/storage"))["projects"].size(), 1u);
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
  r = a.Post("/api/scan", "{}", "application/json");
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
  ASSERT_TRUE(a.Get("/api/status"));
  const std::string other = answer_to_head(f.port, "B", "/api/update", 200000);   // not the owner: its update is refused before it is read
  EXPECT_NE(other.find(" 403 "), std::string::npos) << other;
  const std::string big = answer_to_head(f.port, "A", "/api/tilt", 70 * 1024);
  EXPECT_NE(big.find(" 413 "), std::string::npos) << big;
  EXPECT_NE(big.find("request body too large"), std::string::npos) << big;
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

TEST(WebServer, TheScannerBuildsTheMesh) {
  Fixture f;
  auto a = f.client(), b = f.client("B");
  a.set_read_timeout(10s);
  const auto ask = [](httplib::Client& c, const char* body = "{}") { return c.Post("/api/scan/mesh", body, "application/json"); };
  EXPECT_EQ(ask(a)->status, 404);   // no scan yet
  fs::create_directories(f.dir / "scan");
  write_ply(f.dir / "scan/scan.ply", {ProfilePoint{{1, 2, 3}, 1, 2, 0, 0, 0, {}}});
  EXPECT_EQ(ask(b)->status, 403);
  EXPECT_EQ(ask(a, R"({"cut": -1})")->status, 400);
  auto r = ask(a, R"({"cut": 2.5, "reflections": false, "align": true})");
  ASSERT_EQ(r->status, 200);
  EXPECT_EQ(r->body, "MESH --cut");
  EXPECT_NE(slurp(f.dir / "calls.txt").find("--cut 2.5 --align --keep-reflections"), std::string::npos);
  EXPECT_EQ(ask(a, R"({"poisson": true})")->status, 200);
  EXPECT_NE(slurp(f.dir / "calls.txt").find("--cut 1.5 --poisson"), std::string::npos);
  EXPECT_EQ(ask(a, R"({"size": 0.1})")->status, 200);
  EXPECT_NE(slurp(f.dir / "calls.txt").find("--cut 1.5 --size 0.1"), std::string::npos);
  EXPECT_EQ(ask(a, R"({"size": 0.05})")->status, 400);
  std::ofstream(f.dir / "fail_mesh") << "1";
  r = ask(a);
  EXPECT_EQ(r->status, 500);
  EXPECT_NE(r->body.find("no memory"), std::string::npos);
  fs::remove(f.dir / "fail_mesh");
  // a new scan ends it
  std::ofstream(f.dir / "slow_mesh") << "1";
  int status = 0;
  std::thread waiting([&] { auto c = f.client(); c.set_read_timeout(10s); if (auto q = ask(c)) status = q->status; });
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(a.Post("/api/scan", "{}", "application/json")->status, 200);
  waiting.join();
  EXPECT_EQ(status, 409);
  f.server->jobs().wait();
  EXPECT_FALSE(fs::exists(f.dir / "scan/mesh.bin"));
}

TEST(WebServer, TheScannerMakesCadOfTheMesh) {
  Fixture f;
  auto a = f.client(), b = f.client("B");
  a.set_read_timeout(10s);
  const auto mesh = [&](const char* body = "{}") { return a.Post("/api/scan/mesh", body, "application/json")->status; };
  const auto ask = [](httplib::Client& c) { return c.Post("/api/scan/cad", "{}", "application/json"); };
  const auto made = [&] { size_t n = 0; const std::string c = f.calls(); for (size_t at = 0; (at = c.find("cad /", at)) != std::string::npos; ++at) n++; return n; };
  EXPECT_EQ(ask(a)->status, 409);   // no mesh yet
  EXPECT_EQ(ask(b)->status, 403);
  fs::create_directories(f.dir / "scan");
  write_ply(f.dir / "scan/scan.ply", {ProfilePoint{{1, 2, 3}, 1, 2, 0, 0, 0, {}}});
  ASSERT_EQ(mesh(), 200);
  EXPECT_EQ(a.Get("/files/cad.step")->status, 404);
  for (int i = 0; i < 2; i++) {
    const auto r = ask(a);
    ASSERT_EQ(r->status, 200);
    EXPECT_EQ(json::parse(r->body)["diameter"], 54);
  }
  EXPECT_EQ(made(), 1u);
  EXPECT_EQ(a.Get("/files/cad.step")->body, "STEP\n");
  EXPECT_EQ(a.Get("/files/cad.bin")->body, "VIEW\n");
  EXPECT_EQ(b.Get("/files/cad.step")->status, 403);
  // another mesh: the old CAD is gone; why there is none is told, and is not worked out twice
  std::ofstream(f.dir / "fail_cad") << "1";
  ASSERT_EQ(mesh(R"({"cut": 2})"), 200);
  EXPECT_EQ(a.Get("/files/cad.step")->status, 404);
  for (int i = 0; i < 2; i++) {
    const auto r = ask(a);
    EXPECT_EQ(r->status, 422);
    EXPECT_EQ(json::parse(r->body)["error"], "The side walls are not round");
  }
  EXPECT_EQ(made(), 2u);
  fs::remove(f.dir / "fail_cad");
  // it broke: tried again the next time
  std::ofstream(f.dir / "crash_cad") << "1";
  ASSERT_EQ(mesh(R"({"cut": 3})"), 200);
  EXPECT_EQ(ask(a)->status, 500);
  fs::remove(f.dir / "crash_cad");
  EXPECT_EQ(ask(a)->status, 200);
  // a new scan ends it
  std::ofstream(f.dir / "slow_cad") << "1";
  ASSERT_EQ(mesh(R"({"cut": 4})"), 200);
  int status = 0;
  std::thread waiting([&] { auto c = f.client(); c.set_read_timeout(10s); if (auto q = ask(c)) status = q->status; });
  std::this_thread::sleep_for(300ms);
  EXPECT_EQ(a.Post("/api/scan", "{}", "application/json")->status, 200);
  waiting.join();
  EXPECT_EQ(status, 409);
  f.server->jobs().wait();
  EXPECT_FALSE(fs::exists(f.dir / "scan/cad.step"));
}

// The mesh of a full scan is made when the scan ends, without a page asking; the page then gets that one.
TEST(WebServer, AFullScanGetsItsMeshByItself) {
  for (const bool tilted : {true, false}) {
    Fixture f(10s, kTilts);
    auto a = f.client();
    a.set_read_timeout(10s);
    save_tilt_calib(f.dir);
    std::ofstream(f.dir / "motor") << "";
    std::ofstream(f.dir / "slow") << "";
    ASSERT_EQ(post(a, "/api/scan", {{"tilts", tilted ? json{15} : json::array()}})->status, 200);
    write_ply(f.dir / "scan/scan.ply", {ProfilePoint{{1, 2, 3}, 1, 2, 0, 0, 0, {}}});
    fs::remove(f.dir / "slow");
    const std::string want = std::string(" --cut 1.5") + (tilted ? " --align" : "") + "\n";
    for (int i = 0; i < 80 && f.calls().find(want) == std::string::npos; ++i) std::this_thread::sleep_for(50ms);
    EXPECT_NE(f.calls().find(want), std::string::npos) << f.calls();
    const auto meshes = [&] { size_t n = 0; const std::string c = f.calls(); for (size_t at = 0; (at = c.find(" mesh --scan", at)) != std::string::npos; ++at) n++; return n; };
    const auto ask = [&](const json& b) { return a.Post("/api/scan/mesh", b.dump(), "application/json"); };
    for (int i = 0; i < 2; ++i) EXPECT_EQ(ask({{"cut", 1.5}, {"reflections", true}, {"align", tilted}, {"size", 0}})->status, 200);
    EXPECT_EQ(meshes(), 1u);
    EXPECT_EQ(ask({{"cut", 2}, {"reflections", true}, {"align", tilted}})->status, 200);   // other settings: a new one
    EXPECT_EQ(meshes(), 2u);
  }
}

TEST(WebServer, AStoppedScanGetsNoMeshByItself) {
  Fixture f(10s, kTilts);
  auto a = f.client();
  std::ofstream(f.dir / "motor") << "";
  std::ofstream(f.dir / "slow") << "";
  ASSERT_EQ(post(a, "/api/scan", {{"tilts", json::array()}})->status, 200);
  write_ply(f.dir / "scan/scan.ply", {ProfilePoint{{1, 2, 3}, 1, 2, 0, 0, 0, {}}});
  ASSERT_EQ(post(a, "/api/job/cancel")->status, 200);
  std::this_thread::sleep_for(1500ms);
  EXPECT_EQ(f.calls().find(" mesh --scan"), std::string::npos);
}

TEST(WebServer, PosesAreSentAsTheyAre) {   // packing them took the scanner seconds, again and again during a scan
  Fixture f;
  fs::create_directories(f.dir / "scan");
  const std::string csv(200000, '1');
  std::ofstream(f.dir / "scan/poses.csv") << csv;
  auto a = f.client();
  a.set_decompress(false);
  const auto r = a.Get("/files/poses.csv", httplib::Headers{{"Accept-Encoding", "gzip, deflate, br, zstd"}});
  ASSERT_EQ(r->status, 200);
  EXPECT_FALSE(r->has_header("Content-Encoding"));
  EXPECT_EQ(r->body, csv);
}

// The note of the last dot measurement counts only for the calibration it was made with.
TEST(WebServer, StatusSaysThatACameraHasMovedUntilTheNextCalibration) {
  Fixture f;
  auto a = f.client();
  CalibFile c;
  c.created = "2026-12-31T23:39:02+0000";
  c.model.cam0.K = c.model.cam1.K = cv::Matx33d(1800, 0, 700, 0, 1800, 500, 0, 0, 1);
  c.model.cam0.size = c.model.cam1.size = {1456, 1088};
  c.turntable = TurntableCalib{};
  c.turntable->table.dots.resize(72);
  c.turntable->date = "2027-01-01T00:16:39+0000";
  const auto dir = f.dir / "calib";
  save_calib(dir / "calib.json", c);
  const auto moved = [&] { return J(a.Get("/api/status"))["calib"]["cameras_moved"]; };
  EXPECT_TRUE(moved().is_null());
  note_cameras(dir, c, 0.07);   // warming up
  EXPECT_TRUE(moved().is_null());
  note_cameras(dir, c, 0.10);
  EXPECT_NEAR(moved()["deg"].get<double>(), 0.10, 1e-9);
  note_cameras(dir, c, std::nullopt);
  ASSERT_TRUE(moved().is_object());
  EXPECT_TRUE(moved()["deg"].is_null());
  note_cameras(dir, c, 0.02);   // back where it was
  EXPECT_TRUE(moved().is_null());
  note_cameras(dir, c, 0.10);
  c.turntable->date = "2027-01-01T01:00:00+0000";
  std::this_thread::sleep_for(20ms);
  save_calib(dir / "calib.json", c);
  EXPECT_TRUE(moved().is_null());
}

// The dots go with the cameras as the turntable calibration found them, so a pose after it sees nothing wrong.
TEST(WebServer, StatusSaysThatTheTurntableCalibrationFoundTheCamerasMoved) {
  Fixture f;
  auto a = f.client();
  CalibFile c;
  c.created = "2026-12-31T23:39:02+0000";
  c.model.cam0.K = c.model.cam1.K = cv::Matx33d(1800, 0, 700, 0, 1800, 500, 0, 0, 1);
  c.model.cam0.size = c.model.cam1.size = {1456, 1088};
  c.turntable = TurntableCalib{};
  c.turntable->table.dots.resize(72);
  c.turntable->cam1_turn = {0, 0.12 * CV_PI / 180, 0};
  const auto dir = f.dir / "calib";
  save_calib(dir / "calib.json", c);
  const auto moved = [&] { return J(a.Get("/api/status"))["calib"]["cameras_moved"]; };
  ASSERT_TRUE(moved().is_object());
  EXPECT_NEAR(moved()["deg"].get<double>(), 0.12, 1e-9);
  note_cameras(dir, c, 0.01);
  EXPECT_TRUE(moved().is_object());
  c.turntable->cam1_turn = {0, 0.05 * CV_PI / 180, 0};   // warming up
  std::this_thread::sleep_for(20ms);
  save_calib(dir / "calib.json", c);
  EXPECT_TRUE(moved().is_null());
}

TEST(WebServer, StatusCarriesTheChecksAndTheButtonRunsThem) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(post(a, "/api/calib/check")->status, 400);   // nothing to check
  save_tilt_calib(f.dir);
  const auto dir = f.dir / "calib";
  CalibFile c = load_calib(dir / "calib.json");
  const auto calib = [&] { return J(a.Get("/api/status"))["calib"]; };
  EXPECT_TRUE(calib()["camera_check"].is_null());
  EXPECT_TRUE(calib()["turntable_check"].is_null());
  note_check(dir, c, TurntableCheck{true, 0.2, 0.1, -0.3, 0.26, 0.015, "2027-01-01T11:01:00+0000"});
  EXPECT_EQ(calib()["turntable_check"]["ok"], true);
  EXPECT_NEAR(calib()["turntable_check"]["height_mm"].get<double>(), -0.3, 1e-12);
  EXPECT_NEAR(calib()["turntable_check"]["cam_turn_deg"].get<double>(), 0.015, 1e-12);
  const auto before = fs::last_write_time(dir / "calib.json");
  const auto r = post(a, "/api/calib/check");
  ASSERT_EQ(r->status, 200) << r->body;
  EXPECT_EQ(fs::last_write_time(dir / "calib.json"), before);
}

// What a scan needs is the camera and the turntable calibration.
TEST(WebServer, StatusSaysWhichCalibrationIsThere) {
  Fixture f;
  auto a = f.client();
  EXPECT_EQ(J(a.Get("/api/status"))["calib"]["turntable"], false);
  CalibFile c;
  c.model.cam0.K = c.model.cam1.K = cv::Matx33d(1800, 0, 700, 0, 1800, 500, 0, 0, 1);
  c.model.cam0.size = c.model.cam1.size = {1456, 1088};
  save_calib(f.dir / "calib/calib.json", c);
  json st = J(a.Get("/api/status"));
  EXPECT_EQ(st["calib"]["cameras"], true);
  EXPECT_EQ(st["calib"]["turntable"], false);
  EXPECT_EQ(st["calib"]["fx"], 1800);
  c.turntable = TurntableCalib{};
  c.turntable->table.dots.resize(72);
  std::this_thread::sleep_for(20ms);
  save_calib(f.dir / "calib/calib.json", c);
  EXPECT_EQ(J(a.Get("/api/status"))["calib"]["turntable"], true);
  EXPECT_EQ(J(a.Get("/api/calib/state"))["board"], (json{{"cols", 11}, {"rows", 8}, {"square_mm", 22.0}}));
}

// A settings file the program cannot read must not take the page away: the update that fixes it comes through the page.
TEST(WebServer, StatusTellsABrokenSettingsFile) {
  Fixture ok, f(10s, [](ServerOptions& o) { o.config_error = "key 'peaks.method': expected ..."; });
  auto a = ok.client(), b = f.client();
  EXPECT_TRUE(J(a.Get("/api/status"))["config_error"].is_null());
  EXPECT_EQ(J(b.Get("/api/status"))["config_error"], "key 'peaks.method': expected ...");
}

TEST(WebServer, PosesAreSentFromWhereThePageIs) {
  Fixture f;
  auto a = f.client();
  fs::create_directories(f.dir / "scan");
  std::ofstream(f.dir / "scan/poses.csv") << "frame,turn_deg\n0,1.5\n1,1.5\n";
  EXPECT_EQ(a.Get("/files/poses.csv?from=15")->body, "0,1.5\n1,1.5\n");
  EXPECT_EQ(a.Get("/files/poses.csv?from=21")->body, "1,1.5\n");
  auto r = a.Get("/files/poses.csv?from=27");   // nothing new
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(r->body, "");
  EXPECT_EQ(a.Get("/files/poses.csv?from=99")->status, 416);   // another scan's place
  EXPECT_EQ(a.Get("/files/poses.csv?from=x")->status, 400);
}

// The scan is sent from its file piece by piece: header and points as they were when asked, also while a scan adds to it.
TEST(WebServer, TheScanFileIsSentAsItWasWhenAsked) {
  Fixture f;
  auto a = f.client();
  fs::create_directories(f.dir / "scan");
  std::vector<ProfilePoint> pts(200000);
  for (size_t i = 0; i < pts.size(); ++i) pts[i].X = {float(i), 1, 2};
  PlyAppender p(f.dir / "scan/scan.ply");
  p.append(pts);
  const std::string before = slurp(f.dir / "scan/scan.ply");
  std::string got;
  bool added = false;
  const auto r = a.Get("/files/scan.ply", [&](const char* d, size_t n) {
    if (!added) { added = true; p.append(pts); }
    got.append(d, n);
    return true;
  });
  ASSERT_TRUE(r);
  EXPECT_EQ(r->status, 200);
  EXPECT_EQ(got.size(), before.size());
  EXPECT_TRUE(got == before);
}

TEST(WebServer, FilesNeedAKnownHostToo) {
  Fixture f;
  fs::create_directories(f.dir / "scan");
  { PlyAppender p(f.dir / "scan/scan.ply"); p.append({{{1, 2, 3}, 0.5f, 2, 0, 1.f, 2.f}}); }
  std::ofstream(f.dir / "scan/poses.csv") << "frame\n";
  httplib::Client c("127.0.0.1", f.port);
  c.set_default_headers({{"X-Client-Id", "A"}, {"Host", "rebind.evil.example"}});
  for (const char* path : {"/files/scan.ply", "/files/poses.csv", "/api/scan/rig"}) EXPECT_EQ(c.Get(path)->status, 403) << path;
}
