#include "web/projects.hpp"
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <regex>
#include <set>
#include <nlohmann/json.hpp>
#include "common/version.hpp"
#include "geometry/ply.hpp"
#include "storage/config_json.hpp"
#include "storage/session.hpp"
#include "web/iso_time.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
namespace scanner::web {
namespace {
void write_text(const fs::path& file, const std::string& text) {
  fs::path tmp = file;
  tmp += ".tmp";
  {
    std::ofstream o(tmp, std::ios::trunc);
    o << text;
    if (!o.flush()) throw ProjectError(500, "cannot write " + tmp.string());
  }
  std::error_code ec;
  fs::rename(tmp, file, ec);
  if (ec) throw ProjectError(500, "cannot rename " + tmp.string() + ": " + ec.message());
}
// session.json "name" follows the folder name after a rename or copy.
void set_session_name(const fs::path& dir, const std::string& name) {
  json j;
  {
    std::ifstream in(dir / "session.json");
    try { in >> j; } catch (const std::exception&) { return; }
  }
  j["name"] = name;
  write_text(dir / "session.json", j.dump(2) + "\n");
}
// Stop numbers (stepKKK) and the number of calib pairs among the pair folders NNNN_<type>[_stepKKK]_<index>.
struct PairCounts { std::set<int> steps; int calib = 0; };
PairCounts count_pairs(const fs::path& dir) {
  static const std::regex re(R"(^\d{4}_([a-z_]+?)(?:_step(\d{3}))?_\d+$)");
  PairCounts c;
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    std::smatch m;
    const std::string n = it->path().filename().string();
    if (!it->is_directory() || !std::regex_match(n, m, re)) continue;
    if (m[2].matched) c.steps.insert(std::stoi(m[2].str()));
    else if (m[1] == "calib") ++c.calib;
  }
  return c;
}
std::string modified_iso(const fs::path& p) {
  std::error_code ec;
  const auto t = fs::last_write_time(p, ec);
  if (ec) return "";
  return iso8601(std::chrono::time_point_cast<std::chrono::system_clock::duration>(std::chrono::file_clock::to_sys(t)));
}
}  // namespace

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

ProjectInfo Projects::info(const std::string& name) const {
  const fs::path d = existing(name);
  return {name, project_kind(name), stops(name), modified_iso(d)};
}

std::vector<ProjectInfo> Projects::list() const {
  std::vector<ProjectInfo> out;
  std::error_code ec;
  for (fs::directory_iterator it(root_, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string n = it->path().filename().string();
    if (it->is_directory() && valid_project_name(n) && fs::is_regular_file(it->path() / "session.json"))
      out.push_back(info(n));
  }
  std::sort(out.begin(), out.end(), [](const ProjectInfo& a, const ProjectInfo& b) { return a.name < b.name; });
  return out;
}

std::optional<std::string> Projects::current() const {
  try {
    const fs::path d = Session::current(root_).dir();
    std::error_code ec;
    if (!fs::equivalent(d.parent_path(), root_, ec) || ec) return std::nullopt;
    const std::string n = d.filename().string();
    if (!valid_project_name(n)) return std::nullopt;
    return n;
  } catch (const std::exception&) {
    return std::nullopt;
  }
}

void Projects::create(const std::string& name, const Config& cfg, bool open_it) {
  const fs::path d = dir(name);
  std::error_code ec;
  fs::create_directories(root_, ec);
  if (fs::exists(d)) throw ProjectError(409, "project '" + name + "' already exists");
  if (!fs::create_directory(d, ec) || ec) throw ProjectError(500, "cannot create " + d.string() + ": " + ec.message());
  json j;
  j["name"] = name;
  j["created"] = iso8601_now();
  j["software_version"] = SCANNER_VERSION;
  j["config"] = config_to_json(cfg);
  write_text(d / "session.json", j.dump(2) + "\n");
  if (open_it) open(name);
}

void Projects::open(const std::string& name) { Session::select(root_, existing(name)); }

void Projects::rename(const std::string& from, const std::string& to) {
  const fs::path src = existing(from), dst = dir(to);
  if (fs::exists(dst)) throw ProjectError(409, "project '" + to + "' already exists");
  const bool was_open = current() == from;
  std::error_code ec;
  fs::rename(src, dst, ec);
  if (ec) throw ProjectError(500, "cannot rename " + from + ": " + ec.message());
  set_session_name(dst, to);
  if (was_open) open(to);
}

void Projects::copy(const std::string& from, const std::string& to) {
  const fs::path src = existing(from), dst = dir(to);
  if (fs::exists(dst)) throw ProjectError(409, "project '" + to + "' already exists");
  std::error_code ec;
  fs::copy(src, dst, fs::copy_options::recursive, ec);
  if (ec) {
    fs::remove_all(dst);
    throw ProjectError(500, "cannot copy " + from + ": " + ec.message());
  }
  set_session_name(dst, to);
  open(to);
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
  const fs::path d = existing(name);
  if (current() == name) fs::remove(Session::current_file(root_));
  std::error_code ec;
  fs::remove_all(d, ec);
  if (ec) throw ProjectError(500, "cannot delete " + name + ": " + ec.message());
}

void Projects::save(const std::string& name, const std::string& mode) {
  const fs::path d = existing(name);
  write_text(d / "project.json", json{{"name", name}, {"mode", mode}, {"saved_at", iso8601_now()}}.dump(2) + "\n");
}

int Projects::stops(const std::string& name) const {
  const std::string kind = project_kind(name);
  if (kind == "scan") return int(stop_files(name).size());   // a stop counts once its cloud exists
  const PairCounts c = count_pairs(existing(name));
  return kind == "calib" ? c.calib : int(c.steps.size());
}

int Projects::next_step(const std::string& name) const {
  const PairCounts c = count_pairs(existing(name));
  return c.steps.empty() ? 0 : *c.steps.rbegin() + 1;
}

int Projects::calib_pairs(const std::string& name) const { return count_pairs(existing(name)).calib; }

std::vector<std::string> Projects::stop_files(const std::string& name) const {
  static const std::regex re(R"(^step\d{3}\.ply$)");
  std::vector<std::string> out;
  std::error_code ec;
  for (fs::directory_iterator it(existing(name) / "profiles", ec), end; !ec && it != end; it.increment(ec)) {
    const std::string n = it->path().filename().string();
    if (it->is_regular_file() && std::regex_match(n, re)) out.push_back(n);
  }
  std::sort(out.begin(), out.end());
  return out;
}

std::optional<std::string> Projects::latest_of_kind(const std::string& kind) const {
  std::optional<std::string> best;
  for (const ProjectInfo& p : list())
    if (p.kind == kind) best = p.name;   // list() is sorted; timestamped names sort by time
  return best;
}

std::string merge_export(const fs::path& project_dir, const std::string& format) {
  if (format != "ply" && format != "xyz") throw ProjectError(400, "unknown export format '" + format + "'");
  static const std::regex re(R"(^step\d{3}\.ply$)");
  std::vector<fs::path> files;
  std::error_code ec;
  for (fs::directory_iterator it(project_dir / "profiles", ec), end; !ec && it != end; it.increment(ec))
    if (it->is_regular_file() && std::regex_match(it->path().filename().string(), re)) files.push_back(it->path());
  std::sort(files.begin(), files.end());
  std::vector<ProfilePoint> pts;
  for (const fs::path& f : files) {
    try {
      const auto p = read_ply(f);
      pts.insert(pts.end(), p.begin(), p.end());
    } catch (const std::exception& e) {
      throw ProjectError(500, e.what());
    }
  }
  std::string out;
  if (format == "xyz") {
    char line[96];
    for (const ProfilePoint& p : pts) {
      std::snprintf(line, sizeof line, "%.4f %.4f %.4f\n", p.X[0], p.X[1], p.X[2]);
      out += line;
    }
    return out;
  }
  out = "ply\nformat binary_little_endian 1.0\nelement vertex " + std::to_string(pts.size()) +
        "\nproperty float x\nproperty float y\nproperty float z\nproperty float weight\nproperty uchar source\nend_header\n";
  constexpr size_t kVertexBytes = 4 * sizeof(float) + 1;
  const size_t header = out.size();
  out.resize(header + pts.size() * kVertexBytes);
  char* o = out.data() + header;
  for (const ProfilePoint& p : pts) {   // little-endian host (static_assert in geometry/ply.cpp)
    const float v[4] = {p.X[0], p.X[1], p.X[2], p.weight};
    std::memcpy(o, v, sizeof v);
    o[sizeof v] = char(p.source);
    o += kVertexBytes;
  }
  return out;
}
}  // namespace scanner::web
