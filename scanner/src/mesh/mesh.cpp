#include "mesh/mesh.hpp"
#include "mesh/parallel.hpp"
#include <cstdlib>
#include <limits>
#include <stdexcept>
namespace scanner::mesh {
namespace {
std::vector<std::string> split(const std::string& s, char by) {
  std::vector<std::string> out;
  size_t at = 0;
  for (size_t e; (e = s.find(by, at)) != std::string::npos; at = e + 1) out.push_back(s.substr(at, e - at));
  out.push_back(s.substr(at));
  return out;
}
}  // namespace

Poses read_poses(const std::string& csv, const Rig& rig) {
  const auto lines = split(csv, '\n');
  const auto head = split(lines[0], ',');
  std::array<size_t, 8> col{};
  const char* names[] = {"frame", "valid", "theta_deg", "tilt_x_deg", "tilt_y_deg", "shift_x_mm", "shift_y_mm", "shift_z_mm"};
  for (size_t c = 0; c < col.size(); c++) {
    while (col[c] < head.size() && head[col[c]] != names[c]) col[c]++;
    if (col[c] == head.size()) throw std::runtime_error("poses.csv: unexpected columns");
  }
  V3 c1 = mul_t(rig.stereo_R, rig.stereo_T);
  const V3 centers[2] = {{0, 0, 0}, {-c1[0], -c1[1], -c1[2]}};
  V3 cam[2];
  for (int c = 0; c < 2; c++) cam[c] = mul_t(rig.axis_R, {centers[c][0] - rig.axis_t[0], centers[c][1] - rig.axis_t[1], centers[c][2] - rig.axis_t[2]});
  Poses out;
  std::array<double, 6> last{};
  for (size_t l = 1; l < lines.size(); l++) {
    const auto f = split(lines[l], ',');
    if (f.size() != head.size()) continue;
    std::array<double, 8> v;
    for (size_t c = 0; c < v.size(); c++) v[c] = std::strtod(f[col[c]].c_str(), nullptr);
    if (!(v[0] >= 0) || v[0] > 1e7) continue;
    const uint32_t frame = uint32_t(v[0]);
    if (out.cams.size() < (size_t(frame) + 1) * 6) out.cams.resize((size_t(frame) + 1) * 6, std::numeric_limits<float>::quiet_NaN());
    if (!(v[1] > 0)) continue;
    constexpr double rad = 3.14159265358979323846 / 180;
    const M3 R = mul(rot_exp(v[3] * rad, v[4] * rad, 0), rot_exp(0, 0, v[2] * rad));
    for (int c = 0; c < 2; c++) {
      const V3 p = mul_t(R, {cam[c][0] - v[5], cam[c][1] - v[6], cam[c][2] - v[7]});
      for (int k = 0; k < 3; k++) out.cams[frame * 6 + size_t(c * 3 + k)] = float(p[size_t(k)]);
    }
    const std::array<double, 6> pose{v[2], v[3], v[4], v[5], v[6], v[7]};
    if (!out.stations.empty() && pose == last) { out.stations.back().frames = frame - out.stations.back().first_frame + 1; continue; }
    last = pose;
    out.stations.push_back({frame, 1, v[3], v[4]});
  }
  return out;
}

void keep_only(Points& p, const std::vector<uint8_t>& keep, int threads) {
  const size_t n = p.size(), first = size_t(std::find(keep.begin(), keep.end(), 0) - keep.begin());
  if (first >= n) return;
  const auto pack = [&]<class T>(std::vector<T>& v, size_t per) {
    if (v.empty()) return;
    size_t j = first * per;
    for (size_t i = first; i < n; i++) if (keep[i]) for (size_t a = 0; a < per; a++) v[j++] = v[i * per + a];
    v.resize(j);
  };
  parallel_jobs(threads, 6, [&](size_t job) {
    if (job == 0) pack(p.pos, 3); else if (job == 1) pack(p.w, 1); else if (job == 2) pack(p.frame, 1);
    else if (job == 3) pack(p.src, 1); else if (job == 4) pack(p.col, 3); else pack(p.id, 1);
  });
}

void set_size(Options& o, double mm) {
  const double finer = 0.2 / mm;
  if (o.poisson) o.poisson_cell = mm;
  else { o.voxel = 2 * mm; o.fine = std::max(mm, 0.2 * finer); o.rounds = std::max(1, int(std::lround(5 * finer * finer))); }
  o.min_triangles = uint32_t(std::lround(100 * finer * finer));   // the same area
}

Mesh build(Points& p, Poses poses, const Options& o, const Progress& progress, Alignment* aligned) {
  const auto say = [&](const char* s) { if (progress) progress(s); };
  if (o.align) {
    say("align");
    Alignment a = align_stations(p, poses, o.threads);
    move_stations(p, poses, a.moves, o.threads);
    if (aligned) *aligned = std::move(a);
  }
  if (o.reflections) { say("reflections"); drop_reflections(p, poses, o.threads); }
  say("filter");
  filter(p, o.cut, o.threads);
  say("surface");
  Mesh m = o.poisson ? poisson(p, poses.cams, o) : surface(p, poses.cams, o);
  say("flatten");
  flatten(m, o);
  return m;
}
}  // namespace scanner::mesh
