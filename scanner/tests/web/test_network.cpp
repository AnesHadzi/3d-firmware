#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <unistd.h>
#include "web/network.hpp"
#include "web/projects.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
using namespace scanner::web;
using namespace std::chrono_literals;

namespace {
std::string slurp(const fs::path& f) {
  std::ifstream in(f);
  return std::string(std::istreambuf_iterator<char>(in), {});
}
// Fake nmcli and raspi-config: log every call (one argument per line, then "--") and answer like the real tools.
struct FakeNet {
  fs::path dir;
  explicit FakeNet(bool wifi = true) {
    char t[] = "/tmp/scanner_net_XXXXXX";
    dir = mkdtemp(t);
    const std::string log = (dir / "calls.txt").string();
    std::ofstream nm(dir / "nmcli");
    nm << "#!/bin/sh\n"
          "for a in \"$@\"; do printf '%s\\n' \"$a\" >> '" << log << "'; done; echo -- >> '" << log << "'\n"
          "case \"$*\" in\n"
          "  '-t -f DEVICE,TYPE,STATE,CONNECTION device status')\n"
          "    echo 'eth0:ethernet:connected:Wired connection 1'\n";
    if (wifi) nm << "    echo 'wlan0:wifi:connected:Home\\:Net'\n";
    nm << "    echo 'lo:loopback:connected (externally):lo' ;;\n"
          "  '-t -f DEVICE,TYPE device status')\n"
          "    echo 'eth0:ethernet'\n";
    if (wifi) nm << "    echo 'wlan0:wifi'\n";
    nm << "    ;;\n"
          "  *'device show eth0')\n"
          "    printf '%s\\n' 'GENERAL.HWADDR:D8\\:3A\\:DD\\:00\\:00\\:01' 'IP4.ADDRESS[1]:192.168.1.50/24' "
          "'IP4.GATEWAY:192.168.1.1' 'IP4.DNS[1]:192.168.1.1' 'IP4.DNS[2]:9.9.9.9' ;;\n"
          "  *'device show wlan0')\n"
          "    printf '%s\\n' 'GENERAL.HWADDR:D8\\:3A\\:DD\\:00\\:00\\:02' 'IP4.ADDRESS[1]:10.0.0.7/24' 'IP4.GATEWAY:' ;;\n"
          "  'radio wifi') echo enabled ;;\n"
          "  *'--rescan no') printf '%s\\n' ' :Other:40' '*:Home\\:Net:71' ;;\n"
          "  *'--rescan yes')\n"
          "    printf '%s\\n' ' :Cafe:55:' '*:Home\\:Net:71:WPA2' ' :Home\\:Net:80:WPA2' ' ::90:WPA2' ' :Lab:30:WPA1 WPA2' ;;\n"
          "  '-t -f NAME,TYPE connection show')\n"
          "    printf '%s\\n' 'Wired connection 1:802-3-ethernet' 'Home\\:Net:802-11-wireless' 'Old:802-11-wireless' ;;\n"
          "  *'password wrongpass1'*)\n"
          "    echo 'Error: Connection activation failed: Secrets were required, but not provided.' >&2; exit 4 ;;\n"
          "esac\n"
          "exit 0\n";
    nm.close();
    std::ofstream rc(dir / "raspi-config");
    rc << "#!/bin/sh\n"
          "for a in \"$@\"; do printf '%s\\n' \"$a\" >> '" << log << "'; done; echo -- >> '" << log << "'\n"
          "[ \"$2\" = get_wifi_country ] && echo DE\n"
          "exit 0\n";
    rc.close();
    std::ofstream logger(dir / "logger");   // hostnamectl, systemctl: only log
    logger << "#!/bin/sh\n"
              "for a in \"$@\"; do printf '%s\\n' \"$a\" >> '" << log << "'; done; echo -- >> '" << log << "'\n";
    logger.close();
    std::ofstream(dir / "hosts") << "127.0.0.1\tlocalhost\n127.0.1.1\tscanner3d\n::1\tlocalhost\n";
    fs::permissions(dir / "logger", fs::perms::owner_all);
    fs::permissions(dir / "nmcli", fs::perms::owner_all);
    fs::permissions(dir / "raspi-config", fs::perms::owner_all);
  }
  ~FakeNet() { std::error_code ec; fs::remove_all(dir, ec); }
  NetCommands cmds() const {
    NetCommands c;
    c.prefix = {};
    c.nmcli = (dir / "nmcli").string();
    c.raspi_config = (dir / "raspi-config").string();
    c.hostnamectl = (dir / "logger").string();
    c.systemctl = (dir / "logger").string();
    c.hosts_file = (dir / "hosts").string();   // real sed edits this copy
    c.timeout = 5s;
    return c;
  }
  std::string calls() const { return slurp(dir / "calls.txt"); }
};
int status_of(const std::function<void()>& f) {
  try { f(); } catch (const ProjectError& e) { return e.status; }
  return 0;
}
}  // namespace

TEST(Network, SplitTerse) {
  EXPECT_EQ(split_terse("a:b\\:c:"), (std::vector<std::string>{"a", "b:c", ""}));
  EXPECT_EQ(split_terse("x\\\\y:z"), (std::vector<std::string>{"x\\y", "z"}));
  EXPECT_EQ(split_terse(""), (std::vector<std::string>{""}));
}

TEST(Network, RunCaptureSeparatesStreamsAndTimesOut) {
  CmdResult r = run_capture({"sh", "-c", "echo out; echo err >&2; exit 3"}, 5s);
  EXPECT_EQ(r.code, 3);
  EXPECT_EQ(r.out, "out\n");
  EXPECT_EQ(r.err, "err\n");
  r = run_capture({"sh", "-c", "sleep 5"}, 200ms);
  EXPECT_EQ(r.code, 124);
  r = run_capture({"/nonexistent/tool"}, 1s);
  EXPECT_EQ(r.code, -1);
  EXPECT_NE(r.err.find("cannot run"), std::string::npos);
}

TEST(Network, StatusReportsLanWifiAndVia) {
  FakeNet f;
  Network n(f.cmds());
  const json s = n.status("10.0.0.7");
  ASSERT_TRUE(s["lan"].is_object());
  EXPECT_EQ(s["lan"]["device"], "eth0");
  EXPECT_EQ(s["lan"]["state"], "connected");
  EXPECT_EQ(s["lan"]["connection"], "Wired connection 1");
  EXPECT_EQ(s["lan"]["mac"], "D8:3A:DD:00:00:01");
  EXPECT_EQ(s["lan"]["ipv4"], json::array({"192.168.1.50/24"}));
  EXPECT_EQ(s["lan"]["gateway"], "192.168.1.1");
  EXPECT_EQ(s["lan"]["dns"], json::array({"192.168.1.1", "9.9.9.9"}));
  ASSERT_TRUE(s["wifi"].is_object());
  EXPECT_EQ(s["wifi"]["ssid"], "Home:Net");
  EXPECT_EQ(s["wifi"]["signal"], 71);
  EXPECT_EQ(s["wifi"]["radio"], true);
  EXPECT_EQ(s["wifi"]["country"], "DE");
  EXPECT_TRUE(s["wifi"]["gateway"].is_null());
  EXPECT_EQ(s["wifi"]["saved"], json::array({"Home:Net", "Old"}));
  EXPECT_EQ(s["via"], "wifi");
  EXPECT_EQ(n.status("192.168.1.50")["via"], "lan");
  EXPECT_TRUE(n.status("127.0.0.1")["via"].is_null());
}

TEST(Network, StatusWithoutWifiDevice) {
  FakeNet f(false);
  Network n(f.cmds());
  const json s = n.status("");
  EXPECT_TRUE(s["wifi"].is_null());
  EXPECT_EQ(s["lan"]["device"], "eth0");
  EXPECT_EQ(status_of([&] { n.scan(); }), 409);
  EXPECT_EQ(status_of([&] { n.connect("Home", "password1"); }), 409);
}

TEST(Network, ScanDedupesSkipsHiddenAndSorts) {
  FakeNet f;
  Network n(f.cmds());
  const json nets = n.scan();
  ASSERT_EQ(nets.size(), 3u);
  EXPECT_EQ(nets[0], (json{{"ssid", "Home:Net"}, {"signal", 80}, {"secure", true}, {"in_use", true}}));
  EXPECT_EQ(nets[1], (json{{"ssid", "Cafe"}, {"signal", 55}, {"secure", false}, {"in_use", false}}));
  EXPECT_EQ(nets[2]["ssid"], "Lab");
  EXPECT_NE(f.calls().find("--rescan\nyes\n"), std::string::npos);
}

TEST(Network, ConnectPassesArgumentsWithoutShell) {
  FakeNet f;
  Network n(f.cmds());
  n.connect("My Net; rm -rf /", "pa ss$(id)word");
  EXPECT_NE(f.calls().find("--wait\n40\ndevice\nwifi\nconnect\nMy Net; rm -rf /\npassword\npa ss$(id)word\nifname\nwlan0\n--"),
            std::string::npos);
  n.connect("Open", "");
  EXPECT_NE(f.calls().find("connect\nOpen\nifname\nwlan0\n--"), std::string::npos);
  n.connect("Hex", std::string(64, 'a'));
}

TEST(Network, ConnectValidatesAndReportsFailure) {
  FakeNet f;
  Network n(f.cmds());
  EXPECT_EQ(status_of([&] { n.connect("", "password1"); }), 400);
  EXPECT_EQ(status_of([&] { n.connect(std::string(33, 'x'), "password1"); }), 400);
  EXPECT_EQ(status_of([&] { n.connect("bad\nname", "password1"); }), 400);
  EXPECT_EQ(status_of([&] { n.connect("Home", "short"); }), 400);
  EXPECT_EQ(status_of([&] { n.connect("Home", std::string(64, 'z')); }), 400);
  EXPECT_EQ(status_of([&] { n.connect("Home", "tab\tinside"); }), 400);
  EXPECT_EQ(f.calls().find("connect"), std::string::npos);   // nothing ran
  try {
    n.connect("Home", "wrongpass1");
    FAIL() << "expected an error";
  } catch (const ProjectError& e) {
    EXPECT_EQ(e.status, 502);
    EXPECT_STREQ(e.what(), "connecting to Home failed: Connection activation failed: Secrets were required, but not provided.");
  }
}

TEST(Network, ForgetOnlySavedWifiProfiles) {
  FakeNet f;
  Network n(f.cmds());
  EXPECT_EQ(status_of([&] { n.forget("Wired connection 1"); }), 404);
  EXPECT_EQ(status_of([&] { n.forget("Nope"); }), 404);
  n.forget("Home:Net");
  EXPECT_NE(f.calls().find("connection\ndelete\nid\nHome:Net\n--"), std::string::npos);
}

TEST(Network, SetCountry) {
  FakeNet f;
  Network n(f.cmds());
  n.set_country("de");
  EXPECT_NE(f.calls().find("nonint\ndo_wifi_country\nDE\n--"), std::string::npos);
  EXPECT_NE(f.calls().find("radio\nwifi\non\n--"), std::string::npos);
  EXPECT_EQ(status_of([&] { n.set_country("DEU"); }), 400);
  EXPECT_EQ(status_of([&] { n.set_country("1A"); }), 400);
  EXPECT_EQ(status_of([&] { n.set_country(""); }), 400);
}

TEST(Network, SetHostname) {
  FakeNet f;
  Network n(f.cmds());
  EXPECT_EQ(n.set_hostname("Scanner-Lab2"), "scanner-lab2");
  EXPECT_NE(f.calls().find("set-hostname\nscanner-lab2\n--"), std::string::npos);
  EXPECT_NE(f.calls().find("restart\navahi-daemon\n--"), std::string::npos);
  EXPECT_EQ(slurp(f.dir / "hosts"), "127.0.0.1\tlocalhost\n127.0.1.1\tscanner-lab2\n::1\tlocalhost\n");
  for (const char* bad : {"", "-lab", "lab-", "a b", "lab.local", "lab_1", "x;rm"})
    EXPECT_EQ(status_of([&] { n.set_hostname(bad); }), 400) << bad;
  EXPECT_EQ(status_of([&] { n.set_hostname(std::string(64, 'a')); }), 400);
  EXPECT_EQ(n.set_hostname(std::string(63, 'a')), std::string(63, 'a'));
}
