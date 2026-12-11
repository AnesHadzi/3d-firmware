#include "web/settings.hpp"
#include <algorithm>
#include <fstream>
#include <map>
#include <vector>
#include "web/projects.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
namespace scanner::web {
namespace {
const std::map<std::string, std::vector<std::string>>& allowed() {
  static const std::map<std::string, std::vector<std::string>> a = {
      {"mode", {"auto", "detailed", "quick"}},
      {"finish", {"normal", "dark", "shiny"}},
      {"export_format", {"ply", "xyz", "stl", "obj", "3mf"}},
  };
  return a;
}
}  // namespace

Settings::Settings(fs::path file) : file_(std::move(file)) {}

json Settings::load() const {
  json j = {{"mode", "auto"}, {"finish", "normal"}, {"export_format", "ply"}};
  std::ifstream in(file_);
  if (!in) return j;
  try {
    const json f = json::parse(in);
    for (const auto& [k, vals] : allowed())
      if (f.contains(k) && f[k].is_string() && std::count(vals.begin(), vals.end(), f[k].get<std::string>()))
        j[k] = f[k];
  } catch (const json::exception&) {}   // broken file: defaults, rewritten by the next update
  return j;
}

json Settings::get() const {
  std::lock_guard<std::mutex> g(mu_);
  return load();
}

json Settings::update(const json& patch) {
  if (!patch.is_object()) throw ProjectError(400, "settings must be a JSON object");
  for (const auto& [k, v] : patch.items()) {
    const auto it = allowed().find(k);
    if (it == allowed().end()) throw ProjectError(400, "unknown setting '" + k + "'");
    if (!v.is_string() || !std::count(it->second.begin(), it->second.end(), v.get<std::string>()))
      throw ProjectError(400, "bad value for '" + k + "'");
  }
  std::lock_guard<std::mutex> g(mu_);
  json j = load();
  j.update(patch);
  std::error_code ec;
  fs::create_directories(file_.parent_path(), ec);
  const fs::path tmp = file_.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    out << j.dump(2) << "\n";
    if (!out) throw ProjectError(500, "cannot write " + tmp.string());
  }
  fs::rename(tmp, file_, ec);
  if (ec) throw ProjectError(500, "cannot write " + file_.string() + ": " + ec.message());
  return j;
}
}  // namespace scanner::web
