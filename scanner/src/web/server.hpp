#pragma once
#include <chrono>
#include <condition_variable>
#include <filesystem>
#include <memory>
#include <atomic>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include "calib/calib_checks.hpp"
#include "calib/calib_file.hpp"
#include "common/config.hpp"
#include "web/job.hpp"
#include "web/lock.hpp"
#include "web/network.hpp"
#include "web/projects.hpp"
namespace httplib { class Server; struct Request; struct Response; }
namespace scanner::web {
struct ServerOptions {
  Config cfg;
  std::filesystem::path config_path = "/etc/scanner/scanner.json";
  std::string config_error;             // why the settings file could not be read ("" = it could): the page shows it
  std::string cli = "/proc/self/exe";   // every hardware action runs `<cli> --config <config_path> ...` as a child
  std::filesystem::path web_root = "/usr/share/scanner/web";
  std::filesystem::path three_root = "/usr/share/javascript/three";
  std::string cad = "/usr/lib/scanner/scanner-cad";   // `<cad> MESH OUT_DIR`: CAD of the mesh (src/cad)
  std::string hwcheck = "/usr/lib/scanner/hw_check.sh";
  std::chrono::milliseconds lock_timeout = std::chrono::seconds(10);
  std::chrono::milliseconds kill_after = std::chrono::seconds(5);
  NetCommands net;   // nmcli / raspi-config / hostnamectl for the Network tab and the scanner name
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
// The web UI's HTTP server (routes in server.cpp). Never touches the hardware itself.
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
  std::shared_ptr<const CalibFile> calib();
  std::optional<CameraCheck> camera_check();   // calib.json against its own board pictures (calib_checks.hpp)
  void go_home_after_scan();
  void mesh_after_scan();
  unsigned make_mesh(double cut, bool align, bool keep_reflections, bool poisson, double size = 0);
  std::filesystem::path mesh_file() const { return o_.scan_dir / "mesh.bin"; }
  void drop_cad();   // stops one being made and removes the files. With mesh_mu_ held
  void send_cad(httplib::Response& res, const char* name);
  std::vector<std::string> cli(std::vector<std::string> args) const;
  bool start_job(httplib::Response& res, const std::string& name, std::vector<std::vector<std::string>> cmds,
                 bool off_on_failure = false);
  void require_no_job() const;
  std::filesystem::path pose_file() const;   // <scan_dir>/pose.json: the pose of the station being scanned
  void require_bench() const;   // 404 unless web.bench (Preview page and its API)
  std::string new_calib_folder();   // calib-YYYYMMDD-HHMMSS: the next calibration pictures go into the newest one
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
  JobRunner mesh_jobs_;            // `mesh`, beside the other jobs: it uses no hardware
  std::mutex mesh_mu_;             // guards starting it and reading its result
  std::atomic<unsigned> mesh_run_{0};   // the newest request: older ones give up
  std::vector<std::string> mesh_args_;  // the command of the mesh that is there or being built, empty: none
  JobRunner cad_jobs_;             // the CAD of that mesh, guarded by mesh_mu_ as well
  unsigned cad_run_ = 0;           // the mesh_run_ it was made from
  bool mesh_due_ = false, mesh_align_ = false;   // a full scan was started: its mesh once it is over, fitted if it has tilted turns (guarded by ops_mu_)
  Network net_;
  std::mutex ops_mu_;   // held across "no job running" check + project change / job start
  bool home_due_ = false;          // a scan with tilt was started: home once it is over (guarded by ops_mu_)
  std::atomic<bool> full_scan_{false};   // the last scan started is a full turn: it ends by itself
  std::mutex last_scan_mu_;
  JobStatus last_scan_;            // the scan before the home job
  std::mutex calib_mu_;
  std::shared_ptr<const CalibFile> calib_;   // calib.json as of calib_time_
  std::optional<std::filesystem::file_time_type> calib_time_;
  std::optional<CameraCheck> camera_check_;   // of calib_
  std::atomic<int> scan_id_{0};        // counts started scans: a client that sees it change drops the cloud it holds
  std::atomic<int> scan_streams_{0};   // open /api/scan/stream responses (each holds a server thread): at most one
  std::unique_ptr<httplib::Server> http_;
  std::mutex timer_mu_;
  std::condition_variable timer_cv_;
  bool stopping_ = false;
  std::thread timer_;
};
}  // namespace scanner::web
