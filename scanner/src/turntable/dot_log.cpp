#include "turntable/dot_log.hpp"
#include <cstdio>
#include <fstream>
#include <map>
namespace scanner {
std::vector<DotSight> dot_sights(const StereoModel& m, const DotTable& table, const Rigid& pose, const std::vector<DotFrame>& frames, int rim_samples) {
  std::map<std::pair<int, int>, DotSight> by;
  for (const DotFrame& f : frames) {
    for (const DotMeas& d : f.found) {
      DotSight& s = by[{d.cam, d.idx}];
      s.cam = d.cam; s.dot = d.idx;
      s.u += d.u; s.v += d.v; s.ratio += d.ratio; ++s.frames;
    }
    for (const DotMeas& d : f.kept)
      if (const auto it = by.find({d.cam, d.idx}); it != by.end()) ++it->second.used;
  }
  std::vector<DotSight> out;
  for (auto& [key, s] : by) {
    s.u /= s.frames; s.v /= s.frames; s.ratio /= s.frames;
    cv::Vec2d px;
    if (!predict_dot_pixel(m, s.cam, table.dots[size_t(s.dot)], pose, rim_samples, px)) continue;
    s.du = s.u - px[0]; s.dv = s.v - px[1];
    out.push_back(s);
  }
  return out;
}

void write_dot_log(const std::filesystem::path& f, int run, bool append, const std::vector<DotSight>& rows) {
  std::ofstream out(f, append ? std::ios::app : std::ios::trunc);
  if (!append) out << "run,cam,dot,u,v,du,dv,ratio,frames,used\n";
  char line[160];
  for (const DotSight& s : rows) {
    std::snprintf(line, sizeof line, "%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%d\n", run, s.cam, s.dot, s.u, s.v, s.du, s.dv, s.ratio, s.frames, s.used);
    out << line;
  }
}
}  // namespace scanner
