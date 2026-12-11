#pragma once
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include "common/config.hpp"
namespace scanner::web {
// status: the HTTP status the server answers with (400 bad input, 404 missing, 409 conflict).
struct ProjectError : std::runtime_error {
  int status;
  ProjectError(int s, const std::string& msg) : std::runtime_error(msg), status(s) {}
};
bool valid_project_name(const std::string& name);    // ^[A-Za-z0-9_-]{1,40}$
std::string project_kind(const std::string& name);   // "calib" / "plane" by prefix "calib-" / "plane-", else "scan"
struct ProjectInfo { std::string name, kind; int stops = 0; std::string modified; };   // modified: ISO 8601
// A project is a session directory <root>/<name> (with session.json). The open project is the current session.
// Every name is validated (ProjectError 400) before it touches the file system.
class Projects {
public:
  explicit Projects(std::filesystem::path root);
  const std::filesystem::path& root() const { return root_; }
  std::filesystem::path dir(const std::string& name) const;   // validated, not checked for existence
  std::vector<ProjectInfo> list() const;                       // sorted by name
  ProjectInfo info(const std::string& name) const;
  std::optional<std::string> current() const;                  // the open project, if it lives under root
  void create(const std::string& name, const Config& cfg, bool open_it = true);
  void open(const std::string& name);
  void rename(const std::string& from, const std::string& to);  // the open project stays open
  void copy(const std::string& from, const std::string& to);    // and opens the copy
  void remove(const std::string& name);                         // closes it if open
  void save(const std::string& name, const std::string& mode);  // project.json {"name","mode","saved_at"}
  // scan: profiles/stepKKK.ply files; plane: distinct stop numbers among the pair folders; calib: calib pairs.
  int stops(const std::string& name) const;
  std::uintmax_t bytes(const std::string& name) const;   // size of all files in the project
  int next_step(const std::string& name) const;    // highest stop number + 1 (0 if none)
  int calib_pairs(const std::string& name) const;  // NNNN_calib_* folders
  std::vector<std::string> stop_files(const std::string& name) const;   // profiles/stepKKK.ply, sorted
  std::optional<std::string> latest_of_kind(const std::string& kind) const;   // newest by name (timestamped names)
private:
  std::filesystem::path existing(const std::string& name) const;   // 404 if not a session
  std::filesystem::path root_;
};
// All profiles/stepKKK.ply of a project merged: "ply" = binary PLY (x y z weight source), "xyz" = "x y z" lines.
std::string merge_export(const std::filesystem::path& project_dir, const std::string& format);
}  // namespace scanner::web
