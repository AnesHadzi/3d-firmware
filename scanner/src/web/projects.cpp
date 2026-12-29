#include "web/projects.hpp"
#include <algorithm>
#include <regex>
#include "common/version.hpp"
#include "storage/session.hpp"
#include "web/iso_time.hpp"
namespace fs = std::filesystem;
namespace scanner::web {
bool valid_project_name(const std::string& name) {
  static const std::regex re("^[A-Za-z0-9_-]{1,40}$");
  return name.find('\0') == std::string::npos && std::regex_match(name, re);
}

std::string project_kind(const std::string& name) {
  if (name.rfind("calib-", 0) == 0) return "calib";
  if (name.rfind("plane-", 0) == 0) return "plane";
  return "scan";
}

Projects::Projects(fs::path root) : root_(fs::absolute(std::move(root)).lexically_normal()) {
  if (root_.filename().empty()) root_ = root_.parent_path();
}

fs::path Projects::dir(const std::string& name) const {
  if (!valid_project_name(name)) throw ProjectError(400, "invalid project name '" + name + "'");
  return root_ / name;
}

fs::path Projects::existing(const std::string& name) const {
  const fs::path d = dir(name);
  if (!fs::is_regular_file(d / "session.json")) throw ProjectError(404, "no project '" + name + "'");
  return d;
}

std::vector<ProjectInfo> Projects::list() const {
  std::vector<ProjectInfo> out;
  std::error_code ec;
  for (fs::directory_iterator it(root_, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string n = it->path().filename().string();
    if (!it->is_directory() || !valid_project_name(n) || !fs::is_regular_file(it->path() / "session.json")) continue;
    std::error_code none;
    const auto t = fs::last_write_time(it->path(), none);
    out.push_back({n, project_kind(n), none ? "" : iso8601(std::chrono::time_point_cast<std::chrono::system_clock::duration>(std::chrono::file_clock::to_sys(t)))});
  }
  std::sort(out.begin(), out.end(), [](const ProjectInfo& a, const ProjectInfo& b) { return a.name < b.name; });
  return out;
}

void Projects::create(const std::string& name, const Config& cfg) {
  const fs::path d = dir(name);
  if (fs::exists(d)) throw ProjectError(409, "project '" + name + "' already exists");
  Session::create(d, cfg, SCANNER_VERSION);
}

std::uintmax_t Projects::bytes(const std::string& name) const {
  const fs::path d = existing(name);
  std::uintmax_t n = 0;
  std::error_code ec;
  for (fs::recursive_directory_iterator it(d, ec), end; !ec && it != end; it.increment(ec)) {
    std::error_code e2;
    if (!it->is_regular_file(e2) || it->is_symlink(e2)) continue;
    const std::uintmax_t sz = it->file_size(e2);
    if (!e2) n += sz;
  }
  return n;
}

void Projects::remove(const std::string& name) {
  std::error_code ec;
  fs::remove_all(existing(name), ec);
  if (ec) throw ProjectError(500, "cannot delete " + name + ": " + ec.message());
}

std::optional<std::string> Projects::newest_calib() const {
  std::optional<std::string> best;
  for (const ProjectInfo& p : list())
    if (p.kind == "calib") best = p.name;
  return best;
}
}  // namespace scanner::web
