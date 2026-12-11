#pragma once
#include <chrono>
#include <mutex>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>
namespace scanner::web {
// How the network commands are run. Tests clear `prefix` and point `nmcli` / `raspi_config` at fake scripts.
struct NetCommands {
  std::vector<std::string> prefix{"sudo", "-n"};   // NetworkManager changes need root
  std::string nmcli = "nmcli";
  std::string raspi_config = "raspi-config";
  std::string hostnamectl = "hostnamectl";
  std::string sed = "sed";
  std::string systemctl = "systemctl";
  std::string hosts_file = "/etc/hosts";
  std::chrono::milliseconds timeout = std::chrono::seconds(45);   // longer than nmcli --wait
};

struct CmdResult {
  int code = -1;   // exit code; -1 not started, 124 timed out, 128+n killed by signal n
  std::string out, err;
};
// Runs argv without a shell (posix_spawnp), stdin /dev/null, collecting stdout and stderr. SIGKILL after timeout.
CmdResult run_capture(const std::vector<std::string>& argv, std::chrono::milliseconds timeout);

// One line of `nmcli -t` table output split at unescaped ':' with "\:" and "\\" unescaped.
std::vector<std::string> split_terse(const std::string& line);

// LAN and Wi-Fi state and Wi-Fi setup through NetworkManager (nmcli) and raspi-config (Wi-Fi country).
// User input (SSID, password, profile name, country) is validated and only ever passed as separate argv entries.
// Errors are ProjectError: 400 bad input, 404 unknown profile, 502 the command failed (its message included).
class Network {
public:
  explicit Network(NetCommands c = {});
  // {"lan": {...} | null, "wifi": {...} | null, "via": "lan" | "wifi" | null}. via: the interface whose IPv4
  // address equals local_addr (the address the browser connected to).
  nlohmann::json status(const std::string& local_addr);
  // [{"ssid", "signal" (0-100), "secure", "in_use"}], strongest first, one entry per SSID, hidden networks skipped.
  nlohmann::json scan();
  // Connects wlan to ssid and saves the profile. password: "" for an open network, else 8-63 characters or 64 hex.
  void connect(const std::string& ssid, const std::string& password);
  void forget(const std::string& name);       // deletes a saved Wi-Fi profile
  void set_country(const std::string& code);  // ISO 3166 alpha-2, e.g. "DE"; also unblocks Wi-Fi
  // Scanner name = hostname (reachable as <name>.local): hostnamectl, the 127.0.1.1 line of /etc/hosts, then an
  // avahi-daemon restart so mDNS announces it. Returns the name as set (lower case). 1-63 of a-z 0-9 -, no - at the ends.
  std::string set_hostname(const std::string& name);
private:
  CmdResult nmcli(std::vector<std::string> args);
  CmdResult ok_or_throw(CmdResult r, const std::string& what);
  std::vector<std::string> saved_wifi();
  std::string device_of(const std::string& type);   // first device of that nmcli type, "" if none
  NetCommands c_;
  std::mutex mu_;   // one network command sequence at a time
};
}  // namespace scanner::web
