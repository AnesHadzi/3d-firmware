#include "web/network.hpp"
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <csignal>
#include <cstring>
#include <fcntl.h>
#include <map>
#include <poll.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#include "web/projects.hpp"
extern char** environ;
using nlohmann::json;
namespace scanner::web {
namespace {
std::string trim(std::string s) {
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
  size_t i = 0;
  while (i < s.size() && std::isspace(static_cast<unsigned char>(s[i]))) ++i;
  return s.substr(i);
}
std::vector<std::string> lines_of(const std::string& s) {
  std::vector<std::string> v;
  size_t a = 0;
  while (a < s.size()) {
    size_t b = s.find('\n', a);
    if (b == std::string::npos) b = s.size();
    std::string l = s.substr(a, b - a);
    if (!l.empty() && l.back() == '\r') l.pop_back();
    if (!l.empty()) v.push_back(l);
    a = b + 1;
  }
  return v;
}
std::string unescape(const std::string& s) {
  std::string o;
  for (size_t i = 0; i < s.size(); ++i) {
    if (s[i] == '\\' && i + 1 < s.size()) o += s[++i];
    else o += s[i];
  }
  return o;
}
json str_or_null(const std::string& s) { return s.empty() || s == "--" ? json() : json(s); }
bool printable_ascii(const std::string& s) {
  return std::all_of(s.begin(), s.end(), [](char ch) { return ch >= 0x20 && ch <= 0x7e; });
}
bool is_hex(const std::string& s) {
  return std::all_of(s.begin(), s.end(), [](char ch) { return std::isxdigit(static_cast<unsigned char>(ch)) != 0; });
}
}  // namespace

std::vector<std::string> split_terse(const std::string& line) {
  std::vector<std::string> f(1);
  for (size_t i = 0; i < line.size(); ++i) {
    if (line[i] == '\\' && i + 1 < line.size()) f.back() += line[++i];
    else if (line[i] == ':') f.emplace_back();
    else f.back() += line[i];
  }
  return f;
}

CmdResult run_capture(const std::vector<std::string>& argv, std::chrono::milliseconds timeout) {
  CmdResult r;
  if (argv.empty()) return r;
  int out[2], err[2];
  if (::pipe2(out, O_CLOEXEC) != 0) { r.err = std::strerror(errno); return r; }
  if (::pipe2(err, O_CLOEXEC) != 0) {
    r.err = std::strerror(errno);
    ::close(out[0]); ::close(out[1]);
    return r;
  }
  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&fa, out[1], 1);
  posix_spawn_file_actions_adddup2(&fa, err[1], 2);
  posix_spawn_file_actions_addclosefrom_np(&fa, 3);
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
  sigset_t none, defaults;
  sigemptyset(&none);
  sigemptyset(&defaults);
  for (int s : {SIGINT, SIGTERM, SIGHUP, SIGQUIT, SIGPIPE}) sigaddset(&defaults, s);
  posix_spawnattr_setsigmask(&at, &none);          // the server blocks the termination signals in all threads
  posix_spawnattr_setsigdefault(&at, &defaults);
  posix_spawnattr_setpgroup(&at, 0);
  posix_spawnattr_setflags(&at, POSIX_SPAWN_SETPGROUP | POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
  std::vector<char*> args;
  for (const std::string& a : argv) args.push_back(const_cast<char*>(a.c_str()));
  args.push_back(nullptr);
  pid_t pid = -1;
  const int e = posix_spawnp(&pid, args[0], &fa, &at, args.data(), environ);
  posix_spawn_file_actions_destroy(&fa);
  posix_spawnattr_destroy(&at);
  ::close(out[1]);
  ::close(err[1]);
  if (e) {
    ::close(out[0]); ::close(err[0]);
    r.err = "cannot run " + argv[0] + ": " + std::strerror(e);
    return r;
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  bool timed_out = false;
  pollfd p[2] = {{out[0], POLLIN, 0}, {err[0], POLLIN, 0}};
  std::string* dst[2] = {&r.out, &r.err};
  int open_fds = 2;
  char buf[4096];
  while (open_fds > 0) {
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - std::chrono::steady_clock::now());
    const int n = left.count() > 0 ? ::poll(p, 2, int(left.count())) : 0;
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) {
      ::kill(-pid, SIGTERM);
      timed_out = true;
      break;
    }
    for (int i = 0; i < 2; ++i) {
      if (p[i].fd < 0 || !(p[i].revents & (POLLIN | POLLHUP | POLLERR))) continue;
      const ssize_t k = ::read(p[i].fd, buf, sizeof buf);
      if (k < 0 && errno == EINTR) continue;
      if (k <= 0) {
        ::close(p[i].fd);
        p[i].fd = -1;
        --open_fds;
      } else {
        dst[i]->append(buf, size_t(k));
      }
    }
  }
  for (auto& q : p) if (q.fd >= 0) ::close(q.fd);
  int st = 0;
  if (timed_out) {   // sudo runs the command in its own session: SIGTERM lets sudo pass it on, SIGKILL after 2 s
    const auto kill_at = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    for (;;) {
      const pid_t w = ::waitpid(pid, &st, WNOHANG);
      if (w == pid || (w < 0 && errno != EINTR)) break;
      if (std::chrono::steady_clock::now() >= kill_at) {
        ::kill(-pid, SIGKILL);
        while (::waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
        break;
      }
      ::usleep(20000);
    }
  } else {
    while (::waitpid(pid, &st, 0) < 0 && errno == EINTR) {}
  }
  if (timed_out) {
    r.code = 124;
    r.err += (r.err.empty() ? "" : "\n") + std::string("timed out");
  } else if (WIFEXITED(st)) {
    r.code = WEXITSTATUS(st);
  } else if (WIFSIGNALED(st)) {
    r.code = 128 + WTERMSIG(st);
  }
  return r;
}

Network::Network(NetCommands c) : c_(std::move(c)) {}

CmdResult Network::nmcli(std::vector<std::string> args) {
  std::vector<std::string> argv = c_.prefix;
  argv.push_back(c_.nmcli);
  argv.insert(argv.end(), args.begin(), args.end());
  return run_capture(argv, c_.timeout);
}

CmdResult Network::ok_or_throw(CmdResult r, const std::string& what) {
  if (r.code == 0) return r;
  std::string msg = trim(r.err.empty() ? r.out : r.err);
  if (msg.rfind("Error: ", 0) == 0) msg = msg.substr(7);
  throw ProjectError(502, what + " failed" + (msg.empty() ? "" : ": " + msg));
}

std::string Network::device_of(const std::string& type) {
  const CmdResult r = ok_or_throw(nmcli({"-t", "-f", "DEVICE,TYPE", "device", "status"}), "nmcli device status");
  for (const std::string& l : lines_of(r.out)) {
    const auto f = split_terse(l);
    if (f.size() >= 2 && f[1] == type) return f[0];
  }
  return "";
}

std::vector<std::string> Network::saved_wifi() {
  const CmdResult r = ok_or_throw(nmcli({"-t", "-f", "NAME,TYPE", "connection", "show"}), "nmcli connection show");
  std::vector<std::string> v;
  for (const std::string& l : lines_of(r.out)) {
    const auto f = split_terse(l);
    if (f.size() >= 2 && f[1] == "802-11-wireless") v.push_back(f[0]);
  }
  return v;
}

json Network::status(const std::string& local_addr) {
  std::lock_guard<std::mutex> g(mu_);
  const CmdResult ds = ok_or_throw(nmcli({"-t", "-f", "DEVICE,TYPE,STATE,CONNECTION", "device", "status"}),
                                   "nmcli device status");
  json lan, wifi;
  for (const std::string& l : lines_of(ds.out)) {
    const auto f = split_terse(l);
    if (f.size() < 4) continue;
    json* slot = f[1] == "ethernet" && lan.is_null() ? &lan : f[1] == "wifi" && wifi.is_null() ? &wifi : nullptr;
    if (!slot) continue;
    json d = {{"device", f[0]}, {"state", f[2]}, {"connection", str_or_null(f[3])}, {"mac", nullptr},
              {"ipv4", json::array()}, {"gateway", nullptr}, {"dns", json::array()}};
    const CmdResult sh = nmcli({"-t", "-f", "GENERAL.HWADDR,IP4.ADDRESS,IP4.GATEWAY,IP4.DNS", "device", "show", f[0]});
    for (const std::string& kv : lines_of(sh.out)) {   // "KEY:value" or "KEY[n]:value"
      const size_t c = kv.find(':');
      if (c == std::string::npos) continue;
      std::string key = kv.substr(0, c);
      const std::string val = unescape(kv.substr(c + 1));
      if (const size_t b = key.find('['); b != std::string::npos) key.resize(b);
      if (key == "GENERAL.HWADDR") d["mac"] = str_or_null(val);
      else if (key == "IP4.ADDRESS" && !val.empty()) d["ipv4"].push_back(val);
      else if (key == "IP4.GATEWAY") d["gateway"] = str_or_null(val);
      else if (key == "IP4.DNS" && !val.empty()) d["dns"].push_back(val);
    }
    *slot = d;
  }
  if (!wifi.is_null()) {
    const CmdResult radio = nmcli({"radio", "wifi"});
    wifi["radio"] = trim(radio.out) == "enabled";
    std::vector<std::string> cc = c_.prefix;
    cc.insert(cc.end(), {c_.raspi_config, "nonint", "get_wifi_country"});
    const CmdResult country = run_capture(cc, c_.timeout);
    const std::string code = trim(country.out);
    wifi["country"] = country.code == 0 && code.size() == 2 ? json(code) : json();
    wifi["ssid"] = nullptr;
    wifi["signal"] = nullptr;
    const CmdResult list = nmcli({"-t", "-f", "IN-USE,SSID,SIGNAL", "device", "wifi", "list", "ifname",
                                  wifi["device"].get<std::string>(), "--rescan", "no"});
    for (const std::string& l : lines_of(list.out)) {
      const auto f = split_terse(l);
      if (f.size() >= 3 && f[0] == "*") {
        wifi["ssid"] = str_or_null(f[1]);
        try { wifi["signal"] = std::stoi(f[2]); } catch (const std::exception&) {}
        break;
      }
    }
    json saved = json::array();
    const CmdResult cs = nmcli({"-t", "-f", "NAME,TYPE", "connection", "show"});
    for (const std::string& l : lines_of(cs.out)) {
      const auto f = split_terse(l);
      if (f.size() >= 2 && f[1] == "802-11-wireless") saved.push_back(f[0]);
    }
    wifi["saved"] = saved;
  }
  json via;
  const std::pair<const char*, const json*> ifaces[] = {{"lan", &lan}, {"wifi", &wifi}};
  for (const auto& [name, d] : ifaces) {
    if (d->is_null() || local_addr.empty()) continue;
    for (const auto& a : d->at("ipv4")) {
      const std::string s = a.get<std::string>();
      if (s.substr(0, s.find('/')) == local_addr) via = name;
    }
  }
  return {{"lan", lan}, {"wifi", wifi}, {"via", via}};
}

json Network::scan() {
  std::lock_guard<std::mutex> g(mu_);
  const std::string dev = device_of("wifi");
  if (dev.empty()) throw ProjectError(409, "no Wi-Fi device");
  const CmdResult r = ok_or_throw(nmcli({"-t", "-f", "IN-USE,SSID,SIGNAL,SECURITY", "device", "wifi", "list",
                                         "ifname", dev, "--rescan", "yes"}),
                                  "Wi-Fi scan");
  std::map<std::string, json> best;
  for (const std::string& l : lines_of(r.out)) {
    const auto f = split_terse(l);
    if (f.size() < 4 || f[1].empty()) continue;
    int signal = 0;
    try { signal = std::stoi(f[2]); } catch (const std::exception&) {}
    const std::string sec = trim(f[3]);
    json n = {{"ssid", f[1]}, {"signal", signal}, {"secure", !sec.empty() && sec != "--"}, {"in_use", f[0] == "*"}};
    auto it = best.find(f[1]);
    if (it == best.end()) best.emplace(f[1], n);
    else {
      const bool in_use = it->second["in_use"].get<bool>() || n["in_use"].get<bool>();
      if (signal > it->second["signal"].get<int>()) it->second = n;
      it->second["in_use"] = in_use;
    }
  }
  json out = json::array();
  for (auto& [k, v] : best) out.push_back(v);
  std::stable_sort(out.begin(), out.end(), [](const json& a, const json& b) {
    return a["signal"].get<int>() > b["signal"].get<int>();
  });
  return out;
}

void Network::connect(const std::string& ssid, const std::string& password) {
  if (ssid.empty() || ssid.size() > 32 ||
      std::any_of(ssid.begin(), ssid.end(), [](char ch) { return (unsigned char)ch < 0x20 || ch == 0x7f; }))
    throw ProjectError(400, "network name must be 1-32 bytes without control characters");
  const bool hex64 = password.size() == 64 && is_hex(password);
  if (!password.empty() && !hex64 && (password.size() < 8 || password.size() > 63 || !printable_ascii(password)))
    throw ProjectError(400, "Wi-Fi password must be 8-63 characters (or 64 hex digits)");
  std::lock_guard<std::mutex> g(mu_);
  const std::string dev = device_of("wifi");
  if (dev.empty()) throw ProjectError(409, "no Wi-Fi device");
  nmcli({"radio", "wifi", "on"});
  std::vector<std::string> args{"--wait", "40", "device", "wifi", "connect", ssid};
  if (!password.empty()) args.insert(args.end(), {"password", password});
  args.insert(args.end(), {"ifname", dev});
  ok_or_throw(nmcli(args), "connecting to " + ssid);
}

void Network::forget(const std::string& name) {
  std::lock_guard<std::mutex> g(mu_);
  const auto saved = saved_wifi();
  if (std::find(saved.begin(), saved.end(), name) == saved.end())
    throw ProjectError(404, "no saved Wi-Fi network '" + name + "'");
  ok_or_throw(nmcli({"connection", "delete", "id", name}), "forgetting " + name);
}

void Network::set_country(const std::string& code_in) {
  std::string code = code_in;
  for (char& ch : code) ch = char(std::toupper(static_cast<unsigned char>(ch)));
  if (code.size() != 2 || !std::isalpha(static_cast<unsigned char>(code[0])) ||
      !std::isalpha(static_cast<unsigned char>(code[1])))
    throw ProjectError(400, "country must be a two-letter code such as DE");
  std::lock_guard<std::mutex> g(mu_);
  std::vector<std::string> argv = c_.prefix;
  argv.insert(argv.end(), {c_.raspi_config, "nonint", "do_wifi_country", code});
  ok_or_throw(run_capture(argv, c_.timeout), "setting the Wi-Fi country");
  nmcli({"radio", "wifi", "on"});
}

std::string Network::set_hostname(const std::string& name_in) {
  std::string name = name_in;
  for (char& ch : name) ch = char(std::tolower(static_cast<unsigned char>(ch)));
  const bool chars_ok = std::all_of(name.begin(), name.end(), [](char ch) {
    return (ch >= 'a' && ch <= 'z') || (ch >= '0' && ch <= '9') || ch == '-';
  });
  if (name.empty() || name.size() > 63 || !chars_ok || name.front() == '-' || name.back() == '-')
    throw ProjectError(400, "name must be 1-63 letters, digits or -, not starting or ending with -");
  std::lock_guard<std::mutex> g(mu_);
  auto root = [&](std::vector<std::string> args) {
    std::vector<std::string> argv = c_.prefix;
    argv.insert(argv.end(), args.begin(), args.end());
    return run_capture(argv, c_.timeout);
  };
  ok_or_throw(root({c_.hostnamectl, "set-hostname", name}), "setting the name");
  ok_or_throw(root({c_.sed, "-i", "-E", "s/^127\\.0\\.1\\.1([[:space:]].*)?$/127.0.1.1\\t" + name + "/", c_.hosts_file}),
              "updating " + c_.hosts_file);
  root({c_.systemctl, "restart", "avahi-daemon"});   // best effort: mDNS picks up the new name
  return name;
}
}  // namespace scanner::web
