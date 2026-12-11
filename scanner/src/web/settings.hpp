#pragma once
#include <filesystem>
#include <mutex>
#include <nlohmann/json.hpp>
namespace scanner::web {
// Scanner-wide UI state in one JSON file (default /var/lib/scanner/settings.json): the last scan mode, object finish
// and export format, so every browser starts with what was used last. Package updates never touch the file.
// Keys and values: mode auto|detailed|quick, finish normal|dark|shiny, export_format ply|xyz|stl|obj|3mf.
class Settings {
public:
  explicit Settings(std::filesystem::path file);
  nlohmann::json get() const;   // every key, defaults filled in; a missing or broken file gives the defaults
  // Merges a patch of known keys (ProjectError 400 for an unknown key or value) and writes the file atomically.
  nlohmann::json update(const nlohmann::json& patch);
private:
  nlohmann::json load() const;
  std::filesystem::path file_;
  mutable std::mutex mu_;
};
}  // namespace scanner::web
