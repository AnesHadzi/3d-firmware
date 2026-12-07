#include <iostream>
#include "calib/calib_file.hpp"
#include "calib/plane_fit.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "common/errors.hpp"
namespace fs = std::filesystem;
namespace scanner {
int run_fit_plane(const Config& cfg, const fs::path& session_dir) {
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: fit-plane: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  CalibFile calib = load_calib(cf);
  const Session session = Session::open(session_dir);
  const auto stops = group_stops(list_pairs(session.dir()));
  std::vector<std::pair<Peaks, Peaks>> peaks;
  int missing_off = 0;
  for (const auto& [step, by_index] : stops)
    for (const auto& [index, sp] : by_index) {
      missing_off += sp.off.empty();
      peaks.push_back(stop_peaks(sp, cfg));
    }
  if (missing_off) std::cerr << "warning: " << missing_off << " laser-on pair(s) without laser-off background\n";
  if (peaks.empty()) {
    std::cerr << "scanner: fit-plane: no laser_on pairs in " << session.dir().string() << "\n";
    return kExitFail;
  }
  const fs::path out_dir = fs::path(cfg.capture.calib_dir) / local_stamp("%Y-%m-%d_%H%M%S");
  const fs::path report = out_dir / "plane_report.txt";
  const std::string header = "session: " + session.dir().string() + "\nlaser-on pairs: " + std::to_string(peaks.size()) +
                             " in " + std::to_string(stops.size()) + " stops\n\n";
  PlaneFitReport rep;
  try {
    rep = fit_laser_plane(calib.model, peaks, cfg.profile);
  } catch (const CalibError& e) {
    write_text_file(report, header + "ERROR: " + e.what() + "\n");
    std::cerr << "scanner: fit-plane failed: " << e.what() << " (report: " << report.string() << ")\n";
    return kExitCalib;
  }
  calib.laser_plane = rep.plane;
  calib.plane_date = local_stamp("%Y-%m-%dT%H:%M:%S%z");
  save_calib(cf, calib);
  write_text_file(report, header + rep.text + "\n");
  std::cout << header << rep.text << "\n";
  std::cout << "laser plane written to " << cf.string() << " (report: " << report.string() << ")\n";
  return kExitOk;
}
}  // namespace scanner
