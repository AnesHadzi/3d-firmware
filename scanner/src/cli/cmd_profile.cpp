#include <chrono>
#include <cstdio>
#include <iostream>
#include "calib/calib_file.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "profile/profile.hpp"
namespace fs = std::filesystem;
namespace scanner {
int run_profile(const Config& cfg, const fs::path& session_dir, std::optional<int> step) {
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: profile: " << cf.string() << " not found: run calibrate and fit-plane first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  const Session session = Session::open(session_dir);
  if (!calib.laser_plane)
    std::cerr << "warning: no laser plane in " << cf.string()
              << ": two-camera points only (epipolar search); run 'scanner fit-plane <session>'\n";
  auto stops = group_stops(list_pairs(session.dir()));
  if (step) {
    auto it = stops.find(*step);
    if (it == stops.end()) {
      std::cerr << "scanner: profile: no laser_on pairs for step " << *step << " in " << session.dir().string() << "\n";
      return kExitFail;
    }
    stops = {{it->first, it->second}};
  }
  if (stops.empty()) {
    std::cerr << "scanner: profile: no laser_on pairs in " << session.dir().string() << "\n";
    return kExitFail;
  }
  const fs::path out = session.dir() / "profiles";
  for (const auto& [k, by_index] : stops) {
    const auto t0 = std::chrono::steady_clock::now();
    ProfileResult all;
    int no_off = 0;
    for (const auto& [index, sp] : by_index) {
      no_off += sp.off.empty();
      const auto [p0, p1] = stop_peaks(sp, cfg);
      ProfileResult r = build_profile(calib.model, calib.laser_plane, p0, p1, cfg.profile);
      all.points.insert(all.points.end(), r.points.begin(), r.points.end());
      merge_stats(all.stats, r.stats);
    }
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    write_profile(out, k, all, ms);
    const ProfileStats& s = all.stats;
    std::printf("step %03d: %zu pairs, %zu points (two-cam %d, cam0-only %d, cam1-only %d), rejected %d, unmatched %d, "
                "drift %.3f mm, gap %.3f mm, %.0f ms%s\n",
                k, by_index.size(), all.points.size(), s.two_cam, s.one_cam0, s.one_cam1, s.rejected_plane, s.unmatched,
                s.plane_drift_mm, s.gap_mean_mm, ms, no_off ? " (some pairs without laser-off background)" : "");
  }
  return kExitOk;
}
}  // namespace scanner
