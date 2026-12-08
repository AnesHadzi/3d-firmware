#include <algorithm>
#include <set>
#include <iostream>
#include <nlohmann/json.hpp>
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "common/errors.hpp"
#include "common/version.hpp"
namespace fs = std::filesystem;
namespace scanner {
int run_session_new(const Config& cfg, const std::string& name) {
  Session s = Session::create(cfg.capture.sessions_dir, name, cfg, SCANNER_VERSION);
  std::cout << "session " << s.dir().string() << " created and selected\n";
  return kExitOk;
}

int run_session_use(const Config& cfg, const std::string& name) {
  if (name.empty() || name == "." || name == ".." || name.find('/') != std::string::npos)
    throw CaptureError("invalid session name '" + name + "'");
  const fs::path dir = fs::path(cfg.capture.sessions_dir) / name;
  Session::select(cfg.capture.sessions_dir, dir);
  std::cout << "session " << Session::current(cfg.capture.sessions_dir).dir().string() << " selected\n";
  return kExitOk;
}

int run_session_list(const Config& cfg) {
  const fs::path root = cfg.capture.sessions_dir;
  std::string current;
  try { current = Session::current(root).dir().filename().string(); } catch (const std::exception&) {}
  std::vector<fs::path> dirs;
  std::error_code ec;
  for (fs::directory_iterator it(root, ec), end; !ec && it != end; it.increment(ec))
    if (it->is_directory() && fs::is_regular_file(it->path() / "session.json")) dirs.push_back(it->path());
  std::sort(dirs.begin(), dirs.end());
  if (dirs.empty()) {
    std::cout << "no sessions in " << root.string() << "\n";
    return kExitOk;
  }
  for (const fs::path& d : dirs) {
    int calib = 0, stops = 0;
    std::set<int> steps;
    for (const PairDir& p : list_pairs(d)) {
      if (p.type == FrameType::Calib) ++calib;
      if (p.step >= 0) steps.insert(p.step);
    }
    stops = int(steps.size());
    std::cout << (d.filename().string() == current ? "* " : "  ") << d.filename().string() << "  (" << calib
              << " calib pairs, " << stops << " stops)\n";
  }
  return kExitOk;
}
}  // namespace scanner
