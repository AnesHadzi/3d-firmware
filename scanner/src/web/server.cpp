#include "web/server.hpp"
#include <cctype>
#include <cmath>
#include <cstring>
#include <cstdio>
#include <algorithm>
#include <fstream>
#include <thread>
#include <sys/statvfs.h>
#include <sys/utsname.h>
#include <sys/wait.h>
#include <arpa/inet.h>
#include <unistd.h>
#include <httplib.h>
#include <nlohmann/json.hpp>
#include "calib/calib_file.hpp"
#include "calib/calib_checks.hpp"
#include "calib/cameras_moved.hpp"
#include "calib/calib_report.hpp"
#include "common/version.hpp"
#include "common/util.hpp"
#include "geometry/ply.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
using httplib::Request;
using httplib::Response;
namespace scanner::web {
namespace {
void send_error(Response& res, int status, const std::string& msg) {
  res.status = status;
  res.set_content(json{{"error", msg}}.dump(), "application/json");
}
void send_json(Response& res, const json& j) { res.set_content(j.dump(), "application/json"); }
json body_json(const Request& req) {
  try {
    json j = json::parse(req.body);
    if (!j.is_object()) throw ProjectError(400, "request body must be a JSON object");
    return j;
  } catch (const json::exception&) {
    throw ProjectError(400, "request body is not valid JSON");
  }
}
std::string body_string(const json& j, const char* key) {
  if (!j.contains(key) || !j[key].is_string()) throw ProjectError(400, std::string("missing string field '") + key + "'");
  return j[key].get<std::string>();
}
std::string host_name() {
  char host[256] = {0};
  ::gethostname(host, sizeof host - 1);
  return host;
}
std::string or_unknown(const std::string& s) { return s.empty() ? "unknown" : s; }
// Output of a fixed shell command (no user input ever reaches it).
std::string run_text(const std::string& cmd, int* exit_code = nullptr) {
  std::string out;
  FILE* p = ::popen(cmd.c_str(), "r");
  if (!p) return out;
  char buf[4096];
  size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, p)) > 0) out.append(buf, n);
  const int st = ::pclose(p);
  if (exit_code) *exit_code = WIFEXITED(st) ? WEXITSTATUS(st) : -1;
  return out;
}
json job_json(const JobStatus& s) {
  return {{"name", s.name.empty() ? json() : json(s.name)},
          {"state", to_string(s.state)},
          {"exit_code", s.exit_code ? json(*s.exit_code) : json()},
          {"log", s.log},
          {"started_at", s.started_at.empty() ? json() : json(s.started_at)},
          {"elapsed_s", s.elapsed_s},
          {"station", s.station},
          {"station_s", s.station_s},
          {"cancelled", s.cancelled}};
}
// Preview control file (see capture/preview.hpp): written atomically, read back for partial updates.
struct PreviewCtl { double exp_us, gain; int save; bool mark_clipped; bool zoom; };
PreviewCtl preview_ctl_from(const json& j, PreviewCtl c) {
  if (j.is_object()) {
    if (j.contains("exp_us") && j["exp_us"].is_number()) c.exp_us = j["exp_us"].get<double>();
    if (j.contains("gain") && j["gain"].is_number()) c.gain = j["gain"].get<double>();
    if (j.contains("save") && j["save"].is_number_integer()) c.save = j["save"].get<int>();
    if (j.contains("mark_clipped") && j["mark_clipped"].is_boolean()) c.mark_clipped = j["mark_clipped"].get<bool>();
    if (j.contains("zoom") && j["zoom"].is_boolean()) c.zoom = j["zoom"].get<bool>();
  }
  if (!std::isfinite(c.exp_us) || c.exp_us < 50 || c.exp_us > 50000)
    throw ProjectError(400, "exposure must be 50..50000 us");
  if (!std::isfinite(c.gain) || c.gain < 1 || c.gain > 16) throw ProjectError(400, "gain must be 1..16");
  return c;
}
void write_preview_ctl(const fs::path& dir, const PreviewCtl& c) {
  write_file(dir / "control.json", json{{"exp_us", c.exp_us}, {"gain", c.gain}, {"save", c.save}, {"mark_clipped", c.mark_clipped}, {"zoom", c.zoom}}.dump());
}
json read_preview_ctl(const fs::path& dir) {
  try { return json::parse(read_file(dir / "control.json")); } catch (const json::exception&) { return json::object(); }
}
std::optional<json> read_json_file(const fs::path& f) {
  if (!fs::is_regular_file(f)) return std::nullopt;
  try { return json::parse(read_file(f)); } catch (const std::exception&) { return std::nullopt; }
}

// Header, vertex count and the byte offset of the first vertex of a PLY written by PlyAppender; nullopt if there is none.
struct ScanFile { size_t points = 0, body = 0; std::string header; };
std::optional<ScanFile> scan_file_info(const fs::path& f) {
  std::ifstream in(f, std::ios::binary);
  if (!in) return std::nullopt;
  char buf[512];
  in.read(buf, sizeof buf);
  const std::string head(buf, size_t(in.gcount()));
  const size_t e = head.find("end_header\n"), v = head.find("element vertex ");
  if (e == std::string::npos || v == std::string::npos) return std::nullopt;
  return ScanFile{size_t(std::strtoull(head.c_str() + v + 15, nullptr, 10)), e + 11, head.substr(0, e + 11)};
}

// Answers with `head` and `size` bytes of an open file from `from` on, read piece by piece: a scan of 200 MB is never held in memory.
void send_file(Response& res, std::shared_ptr<std::ifstream> in, size_t from, size_t size, std::string head = {}) {
  res.set_header("Cache-Control", "no-store");
  // not as text: the HTTP library would pack it with its slowest compression, 9.5 s for 2.5 MB on a Pi 5
  res.set_content_provider(head.size() + size, "application/octet-stream", [in, from, head](size_t at, size_t left, httplib::DataSink& sink) {
    if (at < head.size()) return sink.write(head.data() + at, std::min(left, head.size() - at));
    std::string buf(std::min<size_t>(left, 256 * 1024), '\0');
    in->clear();
    in->seekg(std::streamoff(from + at - head.size()));
    in->read(buf.data(), std::streamsize(buf.size()));
    return size_t(in->gcount()) == buf.size() && sink.write(buf.data(), buf.size());
  });
}

void touch_file(const fs::path& f) {
  { std::ofstream(f, std::ios::app); }
  std::error_code ec;
  fs::last_write_time(f, fs::file_time_type::clock::now(), ec);
}
std::string num(double v) {
  char buf[32];
  std::snprintf(buf, sizeof buf, "%.6g", v);
  return buf;
}
// YYYYMMDD-HHMMSS-mmm_camN.png, as run_preview names its saves (nothing else is served from the save directory).
bool saved_frame_name_ok(const std::string& n) {
  static const char* pat = "dddddddd-dddddd-ddd_camX.png";
  if (n.size() != std::strlen(pat)) return false;
  for (size_t i = 0; i < n.size(); ++i) {
    const char p = pat[i];
    if (p == 'd' ? !std::isdigit(static_cast<unsigned char>(n[i])) : p == 'X' ? (n[i] != '0' && n[i] != '1') : n[i] != p)
      return false;
  }
  return true;
}
// One camera's corners in one calibration picture (corners.json).
struct Corners { int n = 0; std::vector<std::pair<double, double>> pts; };
Corners corners_of(const json& c) {
  Corners out{c.value("n", 0), {}};
  for (const auto& q : c.at("pts")) out.pts.emplace_back(q.at(0).get<double>(), q.at(1).get<double>());
  return out;
}
}  // namespace

std::string describe_agent(const std::string& ua) {
  auto has = [&](const char* s) { return ua.find(s) != std::string::npos; };
  std::string browser = has("Edg/") ? "Edge" : has("Firefox/") ? "Firefox" : has("Chrome/") ? "Chrome"
                      : has("Safari/") ? "Safari" : has("curl/") ? "curl" : "Browser";
  std::string os = has("iPhone") || has("iPad") ? "iOS" : has("Android") ? "Android" : has("Mac OS X") ? "macOS"
                 : has("Windows") ? "Windows" : has("Linux") ? "Linux" : "";
  return os.empty() ? browser : browser + " on " + os;
}

bool host_allowed(const std::string& host_header, const std::string& hostname) {
  std::string h = host_header;
  for (char& ch : h) ch = char(std::tolower(static_cast<unsigned char>(ch)));
  unsigned char buf[16];
  if (!h.empty() && h.front() == '[') {   // [IPv6]:port
    const size_t end = h.find(']');
    return end != std::string::npos && inet_pton(AF_INET6, h.substr(1, end - 1).c_str(), buf) == 1;
  }
  if (const size_t colon = h.rfind(':'); colon != std::string::npos) h.resize(colon);
  if (h.empty()) return false;
  if (inet_pton(AF_INET, h.c_str(), buf) == 1 || h == "localhost") return true;
  std::string n = hostname;
  for (char& ch : n) ch = char(std::tolower(static_cast<unsigned char>(ch)));
  return !n.empty() && (h == n || h == n + ".local");
}

Server::Server(ServerOptions o)
    : o_(std::move(o)),
      projects_(o_.cfg.capture.sessions_dir),
      lock_([] { return std::chrono::steady_clock::now(); }, o_.lock_timeout),
      jobs_(cli({"off"}), o_.kill_after),
      mesh_jobs_({}, o_.kill_after),
      cad_jobs_({}, o_.kill_after),
      net_(o_.net),
      http_(std::make_unique<httplib::Server>()) {
  names_.push_back(host_name());
  // Every API body is a small JSON object, except an update file. The pre-routing check runs before the body is read.
  http_->set_payload_max_length(o_.update_max_bytes);
  http_->set_pre_routing_handler([this](const Request& req, Response& res) {
    using R = httplib::Server::HandlerResponse;
    if (req.path == "/api/update" && req.method == "POST") {
      // The update body (up to update_max_bytes) is only read for the owner, never for any client on the network.
      if (!check_host(req, res)) return R::Handled;
      const std::string id = req.get_header_value("X-Client-Id");
      if (id.empty()) { send_error(res, 400, "missing X-Client-Id header"); return R::Handled; }
      if (!lock_.acquire_or_refresh(id, req.remote_addr, describe_agent(req.get_header_value("User-Agent")))) {
        send_error(res, 403, "scanner already in use");
        return R::Handled;
      }
      return R::Unhandled;
    }
    unsigned long long n = 0;
    try { n = std::stoull(req.get_header_value("Content-Length", "0")); } catch (const std::exception&) {}
    if (n <= 64 * 1024 && !req.has_header("Transfer-Encoding")) return R::Unhandled;   // chunked: no length to check
    send_error(res, 413, "request body too large");
    return R::Handled;
  });
  routes();
  timer_ = std::thread([this] {
    std::unique_lock<std::mutex> g(timer_mu_);
    while (!stopping_) {
      timer_cv_.wait_for(g, std::chrono::seconds(1), [this] { return stopping_; });
      if (stopping_) break;
      g.unlock();
      check_expiry();
      mesh_after_scan();   // first: the home job takes the place of the scan
      go_home_after_scan();
      g.lock();
    }
  });
}

Server::~Server() {
  stop();
  {
    std::lock_guard<std::mutex> g(timer_mu_);
    stopping_ = true;
  }
  timer_cv_.notify_all();
  if (timer_.joinable()) timer_.join();
}

bool Server::bind(const std::string& host, int port) { return http_->bind_to_port(host, port); }
int Server::bind_to_any_port(const std::string& host) { return http_->bind_to_any_port(host); }
bool Server::listen_after_bind() { return http_->listen_after_bind(); }
void Server::stop() { http_->stop(); }

std::vector<std::string> Server::cli(std::vector<std::string> args) const {
  std::vector<std::string> v{o_.cli, "--config", o_.config_path.string()};
  v.insert(v.end(), args.begin(), args.end());
  return v;
}

void Server::check_expiry() {
  if (!lock_.release_if_expired() || !jobs_.running()) return;
  // These end by themselves: they go on without their page (a locked phone, a browser tab in the background, a gap in the Wi-Fi),
  // and whoever opens the page next can stop them.
  const std::string job = jobs_.status().name;
  if ((full_scan_ && job == "scan") || job == "calib-turntable" || job == "calib-run") return;
  jobs_.cancel();   // the owner went away mid-job
}

// calib.json, read again only when it has changed: the page asks for it every second. nullptr: none, or not readable.
std::shared_ptr<const CalibFile> Server::calib() {
  const fs::path f = fs::path(o_.cfg.capture.calib_dir) / "calib.json";
  std::error_code ec;
  const auto time = fs::last_write_time(f, ec);
  std::lock_guard<std::mutex> g(calib_mu_);
  if (ec) return nullptr;
  if (!calib_time_ || *calib_time_ != time) {
    calib_time_ = time;
    try { calib_ = std::make_shared<const CalibFile>(load_calib(f)); } catch (const std::exception&) { calib_ = nullptr; }
    camera_check_ = calib_ ? check_cameras(o_.cfg.capture.calib_dir, *calib_) : std::nullopt;
  }
  return calib_;
}

std::optional<CameraCheck> Server::camera_check() {
  calib();   // reads calib.json again if it has changed
  std::lock_guard<std::mutex> g(calib_mu_);
  return camera_check_;
}

// The mesh of the scan with these settings: the one being built or already there, else a new one. With mesh_mu_ held.
unsigned Server::make_mesh(double cut, bool align, bool keep_reflections, bool poisson, double size) {
  std::vector<std::string> args{"mesh", "--scan", o_.scan_dir.string(), "--out", mesh_file().string(), "--cut", num(cut)};
  if (align) args.push_back("--align");
  if (keep_reflections) args.push_back("--keep-reflections");
  if (poisson) args.push_back("--poisson");
  if (size > 0) { args.push_back("--size"); args.push_back(num(size)); }
  if (args == mesh_args_) return mesh_run_;
  ++mesh_run_;
  mesh_jobs_.cancel();
  drop_cad();
  std::error_code ec;
  fs::remove(mesh_file(), ec);
  mesh_args_.clear();
  if (!mesh_jobs_.start("mesh", {cli(args)})) throw ProjectError(409, "the mesh is being built");
  mesh_args_ = args;
  return mesh_run_;
}

void Server::drop_cad() {
  cad_jobs_.cancel();
  cad_run_ = 0;
  std::error_code ec;
  for (const char* f : {"cad.json", "cad.step", "cad.bin"}) fs::remove(o_.scan_dir / f, ec);
}

void Server::send_cad(Response& res, const char* name) {
  const fs::path f = o_.scan_dir / name;
  auto file = std::make_shared<std::ifstream>();
  std::error_code ec;
  std::uintmax_t size = 0;
  {
    std::lock_guard<std::mutex> g(mesh_mu_);
    if (!cad_jobs_.running() && fs::exists(o_.scan_dir / "cad.json", ec)) { size = fs::file_size(f, ec); file->open(f, std::ios::binary); }
  }
  if (ec || !size || !*file) return send_error(res, 404, "no CAD");
  send_file(res, file, 0, size);
}

// A full scan that has ended well gets its mesh at once, with the page's usual settings: it is there when a page asks for it.
void Server::mesh_after_scan() {
  std::lock_guard<std::mutex> ops(ops_mu_);
  const JobStatus job = jobs_.status();
  if (!mesh_due_ || (job.name == "scan" && jobs_.running())) return;
  mesh_due_ = false;
  if (job.name != "scan" || job.state != JobState::Done || !scan_file_info(o_.scan_dir / "scan.ply")) return;
  std::lock_guard<std::mutex> g(mesh_mu_);
  if (!mesh_args_.empty()) return;   // a page was faster
  try { make_mesh(1.5, mesh_align_, false, false); } catch (const std::exception& e) { std::fprintf(stderr, "scanner: mesh after the scan: %s\n", e.what()); }
}

// Once a scan with tilt is over, however it ended, the arm returns to level.
void Server::go_home_after_scan() {
  std::lock_guard<std::mutex> ops(ops_mu_);
  if (!home_due_) return;
  if (jobs_.running()) {
    if (jobs_.status().name != "scan") home_due_ = false;
    return;
  }
  home_due_ = false;
  const JobStatus scan = jobs_.status();
  if (scan.name != "scan" || update_running() || !fs::exists(o_.cfg.motor.device)) return;
  {
    std::lock_guard<std::mutex> g(last_scan_mu_);
    last_scan_ = scan;
  }
  jobs_.start("home", {cli({"tilt", "--home"})});
}

bool Server::check_host(const Request& req, Response& res) const {
  const std::string h = req.get_header_value("Host");
  {
    std::lock_guard<std::mutex> g(names_mu_);
    for (const std::string& n : names_)
      if (host_allowed(h, n)) return true;
  }
  send_error(res, 403, "unexpected Host header");
  return false;
}

Server::Handler Server::owner_only(Handler h) {
  return [this, h](const Request& req, Response& res) {
    if (!check_host(req, res)) return;
    check_expiry();
    const std::string id = req.get_header_value("X-Client-Id");
    if (id.empty()) return send_error(res, 400, "missing X-Client-Id header");
    if (!lock_.acquire_or_refresh(id, req.remote_addr, describe_agent(req.get_header_value("User-Agent"))))
      return send_error(res, 403, "scanner already in use");
    try {
      h(req, res);
    } catch (const ProjectError& e) {
      send_error(res, e.status, e.what());
    } catch (const std::exception& e) {
      send_error(res, 500, e.what());
    }
  };
}

bool Server::start_job(Response& res, const std::string& name, std::vector<std::vector<std::string>> cmds,
                       bool off_on_failure) {
  if (name != "off" && update_running()) {   // the install restarts this service; "all outputs off" stays allowed
    send_error(res, 409, "an update is installing");
    return false;
  }
  if (!jobs_.start(name, std::move(cmds), off_on_failure)) {
    send_error(res, 409, "a job is running");
    return false;
  }
  send_json(res, {{"ok", true}});
  return true;
}

bool Server::update_running() const {
  return !o_.update_active.empty() && run_capture(o_.update_active, std::chrono::seconds(5)).code == 0;
}

fs::path Server::pose_file() const { return o_.scan_dir / "pose.json"; }

void Server::require_bench() const {
  if (!o_.cfg.web.bench) throw ProjectError(404, "bench tools are off (web.bench in scanner.json)");
}

void Server::require_no_job() const {
  if (jobs_.running()) throw ProjectError(409, "a job is running");
  if (update_running()) throw ProjectError(409, "an update is installing");
}

bool Server::preview_running() const {
  const JobStatus st = jobs_.status();
  return st.name == "preview" && st.state == JobState::Running;
}

fs::path Server::preview_save_dir() const {
  return o_.preview_save_dir.empty() ? fs::path(o_.cfg.capture.sessions_dir).parent_path() / "frames"
                                     : o_.preview_save_dir;
}

std::string Server::new_calib_folder() {
  const std::string base = "calib-" + local_time("%Y%m%d-%H%M%S");
  std::string name = base;   // "-2", "-3" within the same second; still sorts after base (newest = last by name)
  for (int k = 2; fs::exists(projects_.dir(name)); ++k) name = base + "-" + std::to_string(k);
  projects_.create(name, o_.cfg);
  return name;
}

void Server::routes() {
  httplib::Server& s = *http_;
  if (fs::is_directory(o_.three_root)) s.set_mount_point("/three", o_.three_root.string());
  if (fs::is_directory(o_.web_root)) s.set_mount_point("/", o_.web_root.string());
  s.set_error_handler([](const Request&, Response& res) {   // errors are JSON, also for unknown routes
    if (res.body.empty()) send_error(res, res.status, res.status == 404 ? "not found" : httplib::status_message(res.status));
  });

  s.Get("/api/status", [this](const Request& req, Response& res) {
    if (!check_host(req, res)) return;
    check_expiry();
    const std::string id = req.get_header_value("X-Client-Id");
    if (id.empty()) return send_error(res, 400, "missing X-Client-Id header");
    const bool owner = lock_.acquire_or_refresh(id, req.remote_addr, describe_agent(req.get_header_value("User-Agent")));
    json j{{"owner", owner}, {"in_use", nullptr}, {"job", job_json(jobs_.status())}, {"calib", nullptr},
           {"bench", o_.cfg.web.bench}, {"config_error", o_.config_error.empty() ? json() : json(o_.config_error)}};
    if (!owner) {
      if (const auto o = lock_.owner_info()) j["in_use"] = {{"ip", o->ip}, {"agent", o->agent}, {"since", o->since}};
      return send_json(res, j);
    }
    if (const auto sf = scan_file_info(o_.scan_dir / "scan.ply")) j["scan"] = {{"points", sf->points}, {"id", scan_id_.load()}, {"record_bytes", kPlyVertexBytes}};   // record: x y z float first, rgb last 3 bytes
    else j["scan"] = nullptr;
    j["motor"] = fs::exists(o_.cfg.motor.device);
    j["tilt"] = {{"min_deg", o_.cfg.motor.tilt_min_deg}, {"max_deg", o_.cfg.motor.tilt_max_deg}, {"scan_deg", o_.cfg.motor.scan_tilts_deg}};
    if (jobs_.status().name == "home") {   // how the scan before it ended
      std::lock_guard<std::mutex> g(last_scan_mu_);
      j["last_scan"] = last_scan_.name.empty() ? json(nullptr) : job_json(last_scan_);
    }
    if (auto pj = read_json_file(pose_file())) { pj->erase("rig_from_turntable"); j["pose"] = *pj; }   // turn, tilt, shift, quality and how far the disc moved since the last pose
    else j["pose"] = nullptr;
    const auto c = calib();
    j["calib"] = {{"cameras", c != nullptr}, {"turntable", c && c->turntable},
                  {"tilt", c && c->turntable && c->turntable->tilt_axis},
                  {"cameras_moved", nullptr},   // by the dots: {"deg": x}, x null: too far to measure
                  {"camera_check", nullptr},      // the calibration on its own board pictures; null: made by an older version
                  {"turntable_check", nullptr},   // the last look at the dots; null: none yet
                  {"fx", c ? c->model.cam0.K(0, 0) : 0.0}};   // focal length in pixels: the viewer sizes points by it
    if (c) {
      const fs::path dir = o_.cfg.capture.calib_dir;
      if (const auto m = cameras_moved(dir, *c)) j["calib"]["cameras_moved"] = {{"deg", m->deg ? json(*m->deg) : json(nullptr)}};
      if (const auto k = camera_check())
        j["calib"]["camera_check"] = {{"ok", k->ok}, {"pictures", k->pictures}, {"size_pct", k->now.size_pct}, {"lines_px", k->now.lines_px},
                                      {"size_then_pct", k->then.size_pct}, {"lines_then_px", k->then.lines_px}};
      if (const auto k = last_turntable_check(dir, *c))
        j["calib"]["turntable_check"] = {{"ok", k->ok}, {"lean_deg", k->lean_deg}, {"center_mm", k->center_mm}, {"height_mm", k->height_mm}, {"rms_px", k->rms_px}, {"cam_turn_deg", k->cam_turn_deg}, {"date", k->date}};
    }
    send_json(res, j);
  });

  // Scan: with the motor board `scan` (a full turn: pose, scan-pose and move at every station), without it one pose
  // measurement and then scan-pose until Stop.
  // {"save_lines": true}: also keeps the pixels around the laser line of every picture (without it: capture.save_lines).
  // {"tilts": [20, -15]}: also a full turn at each of these angles (without the key: motor.scan_tilts_deg).
  s.Post("/api/scan", owner_only([this](const Request& req, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    MotorConfig motor = o_.cfg.motor;
    const json body = body_json(req);
    if (body.contains("tilts")) {
      const json& t = body["tilts"];
      motor.scan_tilts_deg.clear();
      if (!t.is_array()) throw ProjectError(400, "tilts must be a list of angles");
      for (const json& a : t) {
        if (!a.is_number()) throw ProjectError(400, "tilts must be a list of angles");
        if (a.get<double>() != 0) motor.scan_tilts_deg.push_back(a.get<double>());
      }
      if (const std::string e = scan_tilts_error(motor); !e.empty()) throw ProjectError(400, e);
    }
    const bool save_lines = body.contains("save_lines") && body["save_lines"].is_boolean() && body["save_lines"].get<bool>();
    const bool tilts = !motor.scan_tilts_deg.empty(), with_motor = fs::exists(o_.cfg.motor.device);
    const auto c = calib();
    if (tilts && with_motor && !(c && c->turntable && c->turntable->tilt_axis))
      throw ProjectError(409, "the tilt is not calibrated: run the turntable calibration first, it covers all angles");
    {
      std::lock_guard<std::mutex> g(mesh_mu_);   // the scan gets the whole processor
      ++mesh_run_;
      mesh_args_.clear();
      mesh_jobs_.cancel();
      drop_cad();
    }
    // One scan replaces the previous one; it lives in RAM only.
    std::error_code ec;
    fs::remove_all(o_.scan_dir, ec);
    fs::create_directories(o_.scan_dir, ec);
    ++scan_id_;
    const std::string out = o_.scan_dir.string(), pose = pose_file().string();
    full_scan_ = with_motor;
    if (full_scan_) {
      std::vector<std::string> args{"scan", "--out", out, "--pose", pose};
      if (tilts || body.contains("tilts")) {
        std::string list;
        for (double a : motor.scan_tilts_deg) list += (list.empty() ? "" : ",") + num(a);
        args.push_back("--tilts=" + (list.empty() ? "0" : list));   // one word: a list may begin with a minus
      }
      if (save_lines) args.push_back("--save-lines");
      mesh_due_ = start_job(res, "scan", {cli(args)}, true);
      home_due_ = mesh_due_ && tilts;
      mesh_align_ = tilts;
    }
    else {
      std::vector<std::string> args{"scan-pose", "--out", out, "--pose", pose};
      if (save_lines) args.push_back("--save-lines");
      start_job(res, "scan", {cli({"pose", "--out", pose}), cli(args)}, true);
    }   // no motor: until Stop
  }));
  // Turns the disc one step (debug). The job is named "pose" after its button.
  s.Post("/api/pose", owner_only([this](const Request&, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    if (!fs::exists(o_.cfg.motor.device)) throw ProjectError(409, "the motor board is not connected");
    start_job(res, "pose", {cli({"move", num(o_.cfg.motor.step_deg)})});
  }));
  // Tilts by the given angle (positive or negative); the motor is off afterwards.
  s.Post("/api/tilt", owner_only([this](const Request& req, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    const json body = body_json(req);
    const double deg = body.contains("deg") && body["deg"].is_number() ? body["deg"].get<double>() : 0;
    if (!(std::abs(deg) > 0 && std::abs(deg) <= 90)) throw ProjectError(400, "deg must be a number from -90 to 90, not 0");
    if (!fs::exists(o_.cfg.motor.device)) throw ProjectError(409, "the motor board is not connected");
    start_job(res, "tilt", {cli({"tilt", num(deg)})});
  }));
  s.Post("/api/home", owner_only([this](const Request&, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    if (!fs::exists(o_.cfg.motor.device)) throw ProjectError(409, "the motor board is not connected");
    start_job(res, "home", {cli({"tilt", "--home"})});
  }));
  // Read-only, like /files: the live cloud for the viewer (a snapshot, valid at any moment) ...
  s.Get("/files/scan.ply", [this](const Request& req, Response& res) {
    if (!check_host(req, res)) return;
    const fs::path f = o_.scan_dir / "scan.ply";
    const auto info = scan_file_info(f);
    auto in = std::make_shared<std::ifstream>(f, std::ios::binary);
    if (!info || !*in) return send_error(res, 404, "no scan");
    send_file(res, in, info->body, info->points * kPlyVertexBytes, info->header);   // the points the header counts, however many are added meanwhile
  });
  // The turntable pose of every frame (one CSV line each, frame = the number in the cloud's records): the PC needs it
  // to know where the cameras were for each point. The file only grows: ?from=N sends what comes after the first N bytes.
  s.Get("/files/poses.csv", [this](const Request& req, Response& res) {
    if (!check_host(req, res)) return;
    const std::string at = req.has_param("from") ? req.get_param_value("from") : "0";
    if (at.empty() || at.size() > 12 || at.find_first_not_of("0123456789") != std::string::npos) return send_error(res, 400, "from must be a number of bytes");
    const size_t from = std::stoull(at);
    const fs::path f = o_.scan_dir / "poses.csv";
    auto in = std::make_shared<std::ifstream>(f, std::ios::binary);
    if (!fs::is_regular_file(f) || !*in) return send_error(res, 404, "no scan");
    const size_t size = size_t(in->seekg(0, std::ios::end).tellg());
    if (from > size) return send_error(res, 416, "the file is shorter");
    send_file(res, in, from, size - from);
  });
  // The cameras' place in the rig and the turntable axis in the rig (calib.json): with the poses, the PC gets each
  // camera's position in the turntable's frame.
  s.Get("/api/scan/rig", [this](const Request& req, Response& res) {
    if (!check_host(req, res)) return;
    const fs::path f = fs::path(o_.cfg.capture.calib_dir) / "calib.json";
    if (!fs::is_regular_file(f)) return send_error(res, 404, "no calibration");
    try {
      const json c = json::parse(read_file(f));
      const fs::path time = o_.scan_dir / kScanTimeFile;
      const json took = fs::is_regular_file(time) ? json::parse(read_file(time), nullptr, false) : json();
      json rig = {{"stereo", {{"R", c.at("stereo").at("R")}, {"T", c.at("stereo").at("T")}}},
                  {"axis", {{"R", c.at("turntable").at("axis_R")}, {"t", c.at("turntable").at("axis_t")}}},
                  {"step_deg", o_.cfg.motor.step_deg}};
      if (took.is_object() && took.contains("seconds")) rig["scan_s"] = took["seconds"];   // a scan made before 0.2.115 has none
      send_json(res, rig);
    } catch (const std::exception&) {
      send_error(res, 404, "no turntable calibration");
    }
  });
  // The mesh of the scan (web/device_mesh.js reads the file): the one made after the scan, or a new one with other settings. Building takes
  // up to half a minute; a request with other settings or a scan ends it.
  s.Post("/api/scan/mesh", owner_only([this](const Request& req, Response& res) {
    const json body = body_json(req);
    const double cut = body.contains("cut") && body["cut"].is_number() ? body["cut"].get<double>() : 1.5;
    if (!(cut >= 0 && cut <= 100)) throw ProjectError(400, "cut must be 0..100 mm");
    const bool keep = body.contains("reflections") && body["reflections"].is_boolean() && !body["reflections"].get<bool>();
    const bool align = body.contains("align") && body["align"].is_boolean() && body["align"].get<bool>();
    const bool poisson = body.contains("poisson") && body["poisson"].is_boolean() && body["poisson"].get<bool>();
    const double size_mm = body.contains("size") && body["size"].is_number() ? body["size"].get<double>() : 0;   // 0: the usual
    if (size_mm != 0 && !(size_mm >= 0.1 && size_mm <= 0.4)) throw ProjectError(400, "the mesh size must be 0.1..0.4 mm");
    unsigned run;
    {
      std::lock_guard<std::mutex> g(mesh_mu_);
      const std::string job = jobs_.status().name;
      if (jobs_.running() && (job == "scan" || job == "pose")) throw ProjectError(409, "a scan is running");
      if (!scan_file_info(o_.scan_dir / "scan.ply")) throw ProjectError(404, "no scan");
      run = make_mesh(cut, align, keep, poisson, size_mm);
    }
    while (run == mesh_run_ && mesh_jobs_.running()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    auto file = std::make_shared<std::ifstream>();
    std::uintmax_t size = 0;
    {
      std::lock_guard<std::mutex> g(mesh_mu_);
      if (run != mesh_run_) throw ProjectError(409, "a newer mesh was asked for");
      const JobStatus st = mesh_jobs_.status();
      if (st.state != JobState::Done) { mesh_args_.clear(); throw ProjectError(500, st.log.empty() ? "the mesh could not be built" : st.log.back()); }
      std::error_code ec;
      size = fs::file_size(mesh_file(), ec);
      file->open(mesh_file(), std::ios::binary);   // stays readable when a newer mesh replaces it
      if (ec || !size || !*file) { mesh_args_.clear(); throw ProjectError(500, "the mesh could not be read"); }
    }
    send_file(res, file, 0, size);
  }));
  // The CAD of the mesh that is there: its sizes (cad.json), or 422 with the reason why there is none. Takes a few seconds; asked again, the
  // answer is the same one. A new mesh or a scan ends it.
  s.Post("/api/scan/cad", owner_only([this](const Request&, Response& res) {
    unsigned run;
    {
      std::lock_guard<std::mutex> g(mesh_mu_);
      run = mesh_run_;
      if (mesh_args_.empty() || mesh_jobs_.running() || mesh_jobs_.status().state != JobState::Done) throw ProjectError(409, "there is no mesh yet");
      if (cad_run_ != run) {
        drop_cad();
        if (!cad_jobs_.start("cad", {{o_.cad, mesh_file().string(), o_.scan_dir.string()}})) throw ProjectError(409, "the CAD is being made");
        cad_run_ = run;
      }
    }
    while (run == mesh_run_ && cad_jobs_.running()) std::this_thread::sleep_for(std::chrono::milliseconds(20));
    std::lock_guard<std::mutex> g(mesh_mu_);
    if (run != mesh_run_ || cad_run_ != run) throw ProjectError(409, "a newer mesh was asked for");
    const JobStatus st = cad_jobs_.status();
    if (st.state != JobState::Done) {
      if (st.exit_code == 1 && !st.log.empty()) throw ProjectError(422, st.log.back());   // the program's own reason
      cad_run_ = 0;   // it was killed or did not start: the next request tries again
      throw ProjectError(500, "the program that makes the CAD stopped early" + (st.exit_code ? " (code " + std::to_string(*st.exit_code) + ")" : std::string()));
    }
    std::ifstream f(o_.scan_dir / "cad.json");
    const json sizes = json::parse(f, nullptr, false);
    if (sizes.is_discarded()) { cad_run_ = 0; throw ProjectError(500, "the CAD could not be read"); }
    send_json(res, sizes);
  }));
  s.Get("/files/cad.step", owner_only([this](const Request&, Response& res) { send_cad(res, "cad.step"); }));
  s.Get("/files/cad.bin", owner_only([this](const Request&, Response& res) { send_cad(res, "cad.bin"); }));   // for web/cad.js
  // ... and for the viewer and the PC: raw vertex records (kPlyVertexBytes each, layout in the PLY header of
  // /files/scan.ply), from vertex ?from=N, sent as they are produced; the response ends when the scan job ends.
  // Owner only, and one stream at a time: an open stream holds one of the server's threads until the scan ends.
  s.Get("/api/scan/stream", owner_only([this](const Request& req, Response& res) {
    const fs::path f = o_.scan_dir / "scan.ply";
    if (!scan_file_info(f)) return send_error(res, 404, "no scan");
    if (scan_streams_.fetch_add(1) >= 1) {
      --scan_streams_;
      return send_error(res, 409, "a scan stream is already open");
    }
    struct Slot { std::atomic<int>& n; ~Slot() { --n; } };
    auto slot = std::make_shared<Slot>(Slot{scan_streams_});   // released when the response is finished or dropped
    auto next = std::make_shared<size_t>(req.has_param("from") ? std::strtoull(req.get_param_value("from").c_str(), nullptr, 10) : 0);
    res.set_chunked_content_provider("application/octet-stream", [this, f, next, slot](size_t, httplib::DataSink& sink) {
      const auto sf = scan_file_info(f);
      const bool running = jobs_.running();
      if (sf && *next < sf->points) {
        const size_t n = std::min<size_t>(sf->points - *next, 2000);   // vertices per chunk
        std::string buf(n * kPlyVertexBytes, '\0');
        std::ifstream in(f, std::ios::binary);
        in.seekg(std::streamoff(sf->body + *next * kPlyVertexBytes));
        in.read(buf.data(), std::streamsize(buf.size()));
        if (size_t(in.gcount()) != buf.size()) {   // short read: the writer is mid-append, try again shortly
          if (!running) { sink.done(); return true; }
          std::this_thread::sleep_for(std::chrono::milliseconds(40));
          return sink.is_writable();
        }
        if (!sink.write(buf.data(), buf.size())) return false;
        *next += n;
        return true;
      }
      if (!running || !sf) { sink.done(); return true; }
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
      return sink.is_writable();
    });
  }));
  s.Post("/api/job/cancel", owner_only([this](const Request&, Response& res) {
    jobs_.cancel();
    send_json(res, {{"ok", true}});
  }));
  s.Post("/api/off", owner_only([this](const Request&, Response& res) {
    {
      std::lock_guard<std::mutex> ops(ops_mu_);
      home_due_ = false;   // "all outputs off" must not be followed by a move
    }
    if (jobs_.running()) {
      jobs_.cancel();   // runs `scanner off` after the job has stopped
      return send_json(res, {{"ok", true}});
    }
    start_job(res, "off", {cli({"off"})});
  }));

  s.Post("/api/calib/pose", owner_only([this](const Request&, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    std::string p = projects_.newest_calib().value_or("");
    if (p.empty()) p = new_calib_folder();
    start_job(res, "calib-pose", {cli({"calib-pair", "--session", projects_.dir(p).string()})}, true);
  }));
  s.Post("/api/calib/run", owner_only([this](const Request&, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    const auto p = projects_.newest_calib();
    if (!p) throw ProjectError(400, "no calibration pictures: capture poses first");
    start_job(res, "calib-run", {cli({"calibrate", projects_.dir(*p).string()})});
  }));
  s.Post("/api/turntable/calib", owner_only([this](const Request&, Response& res) {   // one hand-turned revolution
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    if (!calib()) throw ProjectError(400, "calibrate the cameras first");
    start_job(res, "calib-turntable", {cli({"turntable-calib"})}, true);
  }));
  // Looks only: the calibration stays as it is. The result comes with /api/status.
  s.Post("/api/calib/check", owner_only([this](const Request&, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    const auto c = calib();
    if (!c || !c->turntable) throw ProjectError(400, "calibrate the cameras and the turntable first");
    start_job(res, "calib-check", {cli({"check-calib"})}, true);
  }));
  s.Post("/api/calib/new", owner_only([this](const Request&, Response& res) {   // "Start over"
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    send_json(res, {{"ok", true}, {"name", new_calib_folder()}});
  }));
  s.Get("/api/calib/state", owner_only([this](const Request&, Response& res) {
    const auto cp = projects_.newest_calib();
    const auto c = calib();
    json report = nullptr;
    if (c) {
      report = {{"created", c->created}, {"rms0", c->rms0}, {"rms1", c->rms1}, {"rms_stereo", c->rms_stereo},
                {"baseline_mm", c->baseline_mm}, {"axis_angle_deg", c->axis_angle_deg}};
    }
    json tt = nullptr;
    if (c && c->turntable)
      tt = {{"date", c->turntable->date}, {"rms_px", c->turntable->rms_px}, {"turn_deg", c->turntable->turn_deg},
            {"frames", c->turntable->frames}, {"ring_radius_mm", c->turntable->ring_radius_mm},
            {"tilt_std_deg", c->turntable->tilt_std_deg}, {"shift_std_mm", c->turntable->shift_std_mm},
            {"dot_sights", c->turntable->dot_sights}};
    send_json(res, {{"turntable_ok", c && c->turntable}, {"turntable", tt},
                    {"board", {{"cols", o_.cfg.board.cols}, {"rows", o_.cfg.board.rows}, {"square_mm", o_.cfg.board.square_x_mm}}},
                    {"poses", cp ? Session::open(projects_.dir(*cp)).pairs().size() : 0},
                    {"cameras_ok", c != nullptr},
                    {"report", report}});
  }));

  // What the poses captured so far cover: the corners found in each pose (corners.json, written by calib-pair) gathered per camera.
  s.Get("/api/calib/coverage", owner_only([this](const Request&, Response& res) {
    const auto cp = projects_.newest_calib();
    json poses = json::array(), pts[2] = {json::array(), json::array()};
    std::vector<std::pair<double, double>> pp[2];
    int w = 0, h = 0;
    if (cp) {
      for (const fs::path& d : Session::open(projects_.dir(*cp)).pairs()) {
        json one = {{"name", d.filename().string()}, {"n0", nullptr}, {"n1", nullptr}};
        if (const auto cj = read_json_file(d / "corners.json")) try {
          const Corners seen[2] = {corners_of(cj->at("cam0")), corners_of(cj->at("cam1"))};
          w = cj->value("w", w); h = cj->value("h", h);
          for (int ci = 0; ci < 2; ++ci) {
            one[ci == 0 ? "n0" : "n1"] = seen[ci].n;
            if (seen[ci].n >= o_.cfg.limits.min_corners)   // only poses the calibration can use count for the coverage
              for (const auto& [x, y] : seen[ci].pts) { pts[ci].push_back({x, y}); pp[ci].emplace_back(x, y); }
          }
        } catch (const json::exception&) {}   // a damaged file: the pose is shown as unknown
        poses.push_back(one);
      }
    }
    json cams = json::array();
    for (int ci = 0; ci < 2; ++ci) {
      const std::vector<int> cells = cell_counts(pp[ci], w, h);
      int filled = 0;
      for (int v : cells) filled += v > 0;
      cams.push_back({{"cells", cells}, {"coverage", filled / 16.0}, {"pts", pts[ci]}});
    }
    send_json(res, {{"w", w}, {"h", h}, {"min_corners", o_.cfg.limits.min_corners}, {"min_coverage", o_.cfg.limits.min_coverage},
                    {"min_poses", o_.cfg.limits.min_images_per_cam}, {"poses", poses}, {"cams", cams}});
  }));
  // The report of the newest camera calibration (also of a failed one).
  s.Get("/api/calib/report", owner_only([this](const Request&, Response& res) {
    fs::path best;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(o_.cfg.capture.calib_dir, ec))
      if (e.is_directory() && fs::exists(e.path() / "calib_report.json") && (best.empty() || e.path().filename() > best.filename())) best = e.path();
    if (best.empty()) return send_json(res, json(nullptr));
    std::ifstream in(best / "calib_report.json");
    json j;
    try { in >> j; } catch (...) { return send_json(res, json(nullptr)); }
    j["folder"] = best.filename().string();
    send_json(res, j);
  }));

  // The stored folders (listed by /api/storage): old calibrations, and scans of versions before 1.0.0.
  s.Delete(R"(/api/projects/([^/]+))", owner_only([this](const Request& req, Response& res) {
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    projects_.remove(req.matches[1]);
    send_json(res, {{"ok", true}});
  }));

  s.Get("/api/system", owner_only([](const Request&, Response& res) {
    std::string ram;
    std::ifstream mi("/proc/meminfo");
    for (std::string line; std::getline(mi, line);) {
      long kb = 0;
      if (std::sscanf(line.c_str(), "MemTotal: %ld kB", &kb) == 1) {
        char b[32];
        std::snprintf(b, sizeof b, "%.1f", double(kb) / (1024.0 * 1024.0));
        ram = b;
        break;
      }
    }
    std::string base;
    std::ifstream os("/etc/os-release");
    for (std::string line; std::getline(os, line);)
      if (line.rfind("PRETTY_NAME=", 0) == 0) {
        base = line.substr(12);
        if (base.size() >= 2 && base.front() == '"' && base.back() == '"') base = base.substr(1, base.size() - 2);
      }
    std::string image;
    {
      std::ifstream rel("/etc/scanner3d-release");
      std::getline(rel, image);
    }
    utsname u{};
    ::uname(&u);
    auto pkg = [](const char* name) {
      return or_unknown(trim(run_text(std::string("dpkg-query -W -f '${Version}' ") + name + " 2>/dev/null")));
    };
    send_json(res, {{"model", or_unknown(trim(read_file("/proc/device-tree/model")))},
                    {"ram_gb", ram.empty() ? json() : json(std::stod(ram))},
                    {"serial", or_unknown(trim(read_file("/proc/device-tree/serial-number")))},
                    {"hostname", or_unknown(host_name())},
                    {"image", or_unknown(trim(image))},
                    {"base", or_unknown(base)},
                    {"kernel", or_unknown(u.release)},
                    {"scanner", SCANNER_VERSION},
                    {"libcamera", pkg("libcamera0.8")},
                    {"opencv", pkg("libopencv-core410")},
                    {"libgpiod", pkg("libgpiod3")}});
  }));
  s.Get("/api/config", owner_only([this](const Request&, Response& res) {
    std::ifstream in(o_.config_path);
    if (!in) throw ProjectError(500, "cannot read " + o_.config_path.string());
    json j;
    try { in >> j; } catch (const json::exception& e) { throw ProjectError(500, e.what()); }
    send_json(res, j);
  }));
  s.Post("/api/hwcheck", owner_only([this](const Request&, Response& res) {
    start_job(res, "hwcheck", {{o_.hwcheck}});
  }));
  // Live preview: a `preview` job keeps the latest views in preview_dir; the routes below only read those files and
  // write control.json (exposure, gain, save counter). Fetching a view keeps the job alive (file `alive`).
  s.Post("/api/preview/start", owner_only([this](const Request& req, Response& res) {
    require_bench();
    const json b = req.body.empty() ? json::object() : body_json(req);
    PreviewCtl c = preview_ctl_from(b, {o_.cfg.capture.exposure_us, o_.cfg.capture.gain, 0, false, false});
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    std::error_code ec;
    fs::create_directories(o_.preview_dir, ec);
    if (ec) throw ProjectError(500, "cannot create " + o_.preview_dir.string() + ": " + ec.message());
    for (const char* f : {"cam0.jpg", "cam1.jpg", "stats.json"}) fs::remove(o_.preview_dir / f, ec);
    write_preview_ctl(o_.preview_dir, c);
    touch_file(o_.preview_dir / "alive");
    start_job(res, "preview", {cli({"preview", "--dir", o_.preview_dir.string(), "--exp-us", num(c.exp_us),
                                    "--gain", num(c.gain), "--save-dir", preview_save_dir().string()})}, true);
  }));
  s.Post("/api/preview/stop", owner_only([this](const Request&, Response& res) {
    require_bench();
    if (preview_running()) jobs_.cancel();
    send_json(res, {{"ok", true}});
  }));
  s.Post("/api/preview/settings", owner_only([this](const Request& req, Response& res) {
    require_bench();
    if (!preview_running()) throw ProjectError(409, "the preview is not running");
    const json b = body_json(req);
    PreviewCtl c = preview_ctl_from(read_preview_ctl(o_.preview_dir), {o_.cfg.capture.exposure_us, o_.cfg.capture.gain, 0, false, false});
    c = preview_ctl_from(b, c);
    if (b.contains("save") && b["save"].is_boolean() && b["save"].get<bool>()) ++c.save;
    write_preview_ctl(o_.preview_dir, c);
    send_json(res, {{"ok", true}, {"exp_us", c.exp_us}, {"gain", c.gain}, {"save", c.save},
                    {"mark_clipped", c.mark_clipped}, {"zoom", c.zoom}});
  }));
  s.Get("/api/preview/view", owner_only([this](const Request& req, Response& res) {
    require_bench();
    const std::string cam = req.get_param_value("cam");
    if (cam != "0" && cam != "1") throw ProjectError(400, "cam must be 0 or 1");
    touch_file(o_.preview_dir / "alive");
    std::string img = read_file(o_.preview_dir / ("cam" + cam + ".jpg"));
    if (img.empty()) throw ProjectError(404, "no view yet");
    res.set_header("Cache-Control", "no-store");
    res.set_content(std::move(img), "image/jpeg");
  }));
  s.Get("/api/preview/stats", owner_only([this](const Request&, Response& res) {
    require_bench();
    json stats = nullptr;
    try { stats = json::parse(read_file(o_.preview_dir / "stats.json")); } catch (const json::exception&) {}
    send_json(res, {{"running", preview_running()}, {"job", job_json(jobs_.status())}, {"stats", stats}});
  }));
  s.Get("/api/preview/file", owner_only([this](const Request& req, Response& res) {
    require_bench();
    const std::string name = req.get_param_value("name");
    if (!saved_frame_name_ok(name)) throw ProjectError(400, "invalid file name");
    std::string data = read_file(preview_save_dir() / name);
    if (data.empty()) throw ProjectError(404, "no such file");
    res.set_header("Content-Disposition", "attachment; filename=\"" + name + "\"");
    res.set_content(std::move(data), "image/png");
  }));
  s.Get("/api/logs", owner_only([](const Request&, Response& res) {
    res.set_content(run_text("journalctl -u scanner-web -n 500 --no-pager 2>&1"), "text/plain");
  }));
  // Network panel: LAN state, Wi-Fi state and setup (nmcli). Independent of jobs; Network serializes its commands.
  s.Get("/api/network", owner_only([this](const Request& req, Response& res) {
    send_json(res, net_.status(req.local_addr));
  }));
  s.Get("/api/wifi/scan", owner_only([this](const Request&, Response& res) {
    send_json(res, {{"networks", net_.scan()}});
  }));
  s.Post("/api/wifi/connect", owner_only([this](const Request& req, Response& res) {
    const json b = body_json(req);
    std::string password;
    if (b.contains("password") && !b["password"].is_null()) password = body_string(b, "password");
    net_.connect(body_string(b, "ssid"), password);
    send_json(res, {{"ok", true}});
  }));
  s.Post("/api/wifi/forget", owner_only([this](const Request& req, Response& res) {
    net_.forget(body_string(body_json(req), "name"));
    send_json(res, {{"ok", true}});
  }));
  s.Post("/api/wifi/country", owner_only([this](const Request& req, Response& res) {
    net_.set_country(body_string(body_json(req), "code"));
    send_json(res, {{"ok", true}});
  }));
  s.Get("/api/scanner/name", owner_only([](const Request&, Response& res) { send_json(res, {{"name", host_name()}}); }));
  s.Post("/api/scanner/name", owner_only([this](const Request& req, Response& res) {
    const std::string name = net_.set_hostname(body_string(body_json(req), "name"));
    {
      std::lock_guard<std::mutex> g(names_mu_);   // the old name keeps working until the next restart
      names_.push_back(name);
    }
    send_json(res, {{"name", name}});
  }));
  s.Get("/api/storage", owner_only([this](const Request&, Response& res) {
    struct statvfs v{};
    json j{{"total_bytes", nullptr}, {"free_bytes", nullptr}, {"projects", json::array()}};
    if (::statvfs(projects_.root().c_str(), &v) == 0) {
      j["total_bytes"] = std::uintmax_t(v.f_blocks) * v.f_frsize;
      j["free_bytes"] = std::uintmax_t(v.f_bavail) * v.f_frsize;
    }
    std::vector<std::pair<std::uintmax_t, ProjectInfo>> ps;
    for (const ProjectInfo& p : projects_.list()) ps.emplace_back(projects_.bytes(p.name), p);
    std::stable_sort(ps.begin(), ps.end(), [](const auto& a, const auto& b) { return a.first > b.first; });
    for (const auto& [n, p] : ps)
      j["projects"].push_back({{"name", p.name}, {"kind", p.kind}, {"bytes", n}, {"modified", p.modified}});
    send_json(res, j);
  }));
  s.Get("/api/update", owner_only([this](const Request&, Response& res) {
    json last;
    try { last = json::parse(read_file(o_.update_state / "result.json")); } catch (const json::exception&) {}
    std::string log = read_file(o_.update_state / "update.log");
    if (log.size() > 16384) log = log.substr(log.size() - 16384);
    send_json(res, {{"version", SCANNER_VERSION}, {"installing", update_running()}, {"last", last}, {"log", log}});
  }));
  s.Post("/api/update", owner_only([this](const Request& req, Response& res) {
    if (req.body.empty()) throw ProjectError(400, "no update file");
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();   // also refuses while an update is installing
    std::error_code ec;
    fs::create_directories(o_.update_dir, ec);
    const fs::path file = o_.update_dir / "upload.update";
    {
      std::ofstream out(file, std::ios::binary | std::ios::trunc);
      out.write(req.body.data(), std::streamsize(req.body.size()));
      if (!out) throw ProjectError(500, "cannot store the update file in " + o_.update_dir.string());
    }
    // The same or an older signed app may be installed too (a downgrade on purpose), so always --allow-older.
    std::vector<std::string> verify{o_.updater, "verify", file.string(), "--allow-older"};
    const CmdResult v = run_capture(verify, std::chrono::seconds(60));
    if (v.code != 0) {
      fs::remove(file, ec);
      const std::string msg = trim(v.err.empty() ? v.out : v.err);
      throw ProjectError(400, msg.empty() ? "update file rejected" : msg);
    }
    json info;
    try { info = json::parse(v.out); } catch (const json::exception&) { info = json::object(); }
    std::vector<std::string> launch = o_.update_launch;
    launch.insert(launch.end(), {o_.updater, "install", file.string(), "--allow-older"});
    const CmdResult l = run_capture(launch, std::chrono::seconds(30));
    if (l.code != 0) throw ProjectError(500, "cannot start the install: " + trim(l.err.empty() ? l.out : l.err));
    send_json(res, {{"ok", true}, {"version", info.value("version", "")}, {"installed", info.value("installed", "")}});
  }));
  s.Post("/api/power", owner_only([this](const Request& req, Response& res) {
    const std::string action = body_string(body_json(req), "action");
    if (action != "reboot" && action != "shutdown") throw ProjectError(400, "unknown action '" + action + "'");
    std::lock_guard<std::mutex> ops(ops_mu_);
    require_no_job();
    int code = -1;
    const std::string out = run_text(std::string("sudo -n systemctl ") + (action == "reboot" ? "reboot" : "poweroff") +
                                     " 2>&1", &code);
    if (code != 0) throw ProjectError(500, "systemctl " + action + " failed: " + trim(out));
    send_json(res, {{"ok", true}});
  }));
}
}  // namespace scanner::web
