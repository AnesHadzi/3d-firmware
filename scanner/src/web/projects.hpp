#pragma once
#include <cstdint>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>
#include "common/config.hpp"
namespace scanner::web {
// An error the server answers with (400 bad input, 404 missing, 409 conflict, ...).
struct ProjectError : std::runtime_error {
  int status;
  ProjectError(int s, const std::string& msg) : std::runtime_error(msg), status(s) {}
};
bool valid_project_name(const std::string& name);    // ^[A-Za-z0-9_-]{1,40}$
// "calib" for calib-<time>, the pictures of a camera calibration; "plane" / "scan": left by versions before 1.0.0.
std::string project_kind(const std::string& name);
struct ProjectInfo { std::string name, kind, modified; };   // modified: ISO 8601
// The stored folders <root>/<name>, each a Session. Every name is validated (ProjectError 400) before it touches the file system.
class Projects {
public:
  explicit Projects(std::filesystem::path root);
  const std::filesystem::path& root() const { return root_; }
  std::filesystem::path dir(const std::string& name) const;   // validated, not checked for existence
  std::vector<ProjectInfo> list() const;                       // sorted by name
  std::uintmax_t bytes(const std::string& name) const;         // size of all files in it
  std::optional<std::string> newest_calib() const;             // by name: the names carry their time
  void create(const std::string& name, const Config& cfg);
  void remove(const std::string& name);
private:
  std::filesystem::path existing(const std::string& name) const;   // 404 if not a session
  std::filesystem::path root_;
};
}  // namespace scanner::web
