#pragma once
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <atomic>
#include <mutex>
#include <string>
#include <thread>
#include "common/config.hpp"
#include "web/job.hpp"
#include "web/lock.hpp"
#include "web/network.hpp"
#include "web/projects.hpp"
#include "web/settings.hpp"
namespace httplib { class Server; struct Request; struct Response; }
namespace scanner::web {
struct ServerOptions {
  Config cfg;
  std::filesystem::path config_path = "/etc/scanner/scanner.json";
  std::string cli = "/proc/self/exe";   // every hardware action runs `<cli> --config <config_path> ...` as a child
  std::filesystem::path web_root = "/usr/share/scanner/web";
  std::filesystem::path three_root = "/usr/share/javascript/three";
  std::string hwcheck = "/usr/lib/scanner/hw_check.sh";
  std::chrono::milliseconds lock_timeout = std::chrono::seconds(10);
  std::chrono::milliseconds kill_after = std::chrono::seconds(5);
  NetCommands net;   // nmcli / raspi-config / hostnamectl for the Network tab and the scanner name
  std::filesystem::path settings_path = "/var/lib/scanner/settings.json";
  // App updates (Settings -> Updates): `<updater> verify FILE` as this user, then `<update_launch> <updater> install
  // FILE` as a transient systemd unit (root) that outlives the restart of this service. update_active: exit 0 while
  // that unit runs.
  std::string updater = "/usr/lib/scanner/scanner-update";
  std::filesystem::path update_dir = "/var/lib/scanner/updates";         // uploads (this user writes)
  std::filesystem::path update_state = "/var/lib/scanner-update";        // result.json, update.log (root writes)
  std::vector<std::string> update_launch{"sudo", "-n", "systemd-run", "--unit=scanner-update", "--collect", "--quiet", "--"};
  std::vector<std::string> update_active{"systemctl", "is-active", "--quiet", "scanner-update"};
  size_t update_max_bytes = 64 * 1024 * 1024;   // every other request body is limited to 64 KiB
  // Live preview (`<cli> preview` job): views and control.json on tmpfs; full-resolution saves (empty:
  // <sessions_dir>/../frames, the CLI's default).
  std::filesystem::path preview_dir = "/run/scanner/preview";
  // Live scan (`<cli> scan` job): scan.ply and scan.json on tmpfs, never the SD card.
  std::filesystem::path scan_dir = "/run/scanner/scan";
  std::filesystem::path preview_save_dir;
};
// "Chrome on macOS" etc. from a User-Agent header.
std::string describe_agent(const std::string& user_agent);
// DNS-rebinding guard: true if the Host header (port ignored, case-insensitive) is an IP literal, "localhost",
// `hostname` or `hostname`.local.
bool host_allowed(const std::string& host_header, const std::string& hostname);
// The web UI's HTTP server (API in docs/superpowers/plans/2026-12-08-web-ui.md). Never touches the hardware itself.
class Server {
public:
  explicit Server(ServerOptions o);
  ~Server();
  Server(const Server&) = delete;
  Server& operator=(const Server&) = delete;
  bool bind(const std::string& host, int port);
  int bind_to_any_port(const std::string& host);   // returns the port (tests)
  bool listen_after_bind();                        // blocks until stop()
  void stop();
  JobRunner& jobs() { return jobs_; }
private:
  using Handler = std::function<void(const httplib::Request&, httplib::Response&)>;
  void routes();
  Handler owner_only(Handler h);
  void check_expiry();
  void go_home_after_scan();
  std::vector<std::string> cli(std::vector<std::string> args) const;
  bool start_job(httplib::Response& res, const std::string& name, std::vector<std::vector<std::string>> cmds,
                 bool off_on_failure = false);
  void require_no_job() const;
  std::filesystem::path pose_file() const;   // <scan_dir>/pose.json: the pose the scan was started or resumed with
  bool can_resume() const;
  void require_bench() const;   // 404 unless web.bench (Preview page and its API)
  // Calibration ("calib") and laser plane ("plane") captures go into the newest project of that kind, never the
  // open project. newest(): "" if none. newest_or_create(): creates <kind>-YYYYMMDD-HHMMSS (not opened) if none.
  std::string newest(const std::string& kind) const;
  std::string newest_or_create(const std::string& kind);
  std::string create_calib_project(const std::string& kind);
  bool check_host(const httplib::Request& req, httplib::Response& res) const;   // false: 403 sent
  bool update_running() const;
  bool preview_running() const;
  std::filesystem::path preview_save_dir() const;
  ServerOptions o_;
  mutable std::mutex names_mu_;
  std::vector<std::string> names_;   // host names accepted in the Host header: the boot hostname and renames since
  Projects projects_;
  OwnerLock lock_;
  JobRunner jobs_;
  Network net_;
  Settings settings_;
  std::mutex ops_mu_;   // held across "no job running" check + project change / job start
  bool home_due_ = false;          // a full scan was started: home once it is over (guarded by ops_mu_)
  std::mutex last_scan_mu_;
  JobStatus last_scan_;            // the scan before the home job
  std::atomic<int> scan_id_{0};        // counts started scans: a client that sees it change drops the cloud it holds
  std::atomic<int> scan_streams_{0};   // open /api/scan/stream responses (each holds a server thread): at most one
  std::unique_ptr<httplib::Server> http_;
  std::mutex timer_mu_;
  std::condition_variable timer_cv_;
  bool stopping_ = false;
  std::thread timer_;
};
}  // namespace scanner::web
