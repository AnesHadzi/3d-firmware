#include <sys/resource.h>
#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <iostream>
#include <iterator>
#include <sstream>
#include "calib/calib_file.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "geometry/ply.hpp"
#include "mesh/mesh.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
// All points of a scan.ply written by PlyAppender (kPlyVertexBytes per point).
mesh::Points read_scan(const fs::path& file) {
  std::ifstream f(file, std::ios::binary);
  if (!f) throw std::runtime_error("cannot read " + file.string());
  std::string line;
  size_t n = 0;
  while (std::getline(f, line) && line != "end_header") if (line.starts_with("element vertex ")) n = std::stoul(line.substr(15));
  if (!f) throw std::runtime_error(file.string() + ": no PLY header");
  const std::streamoff body = f.tellg();
  f.seekg(0, std::ios::end);
  if (size_t(std::streamoff(f.tellg()) - body) < n * kPlyVertexBytes) throw std::runtime_error(file.string() + " is cut off");
  f.seekg(body);
  mesh::Points p;
  p.pos.resize(n * 3); p.w.resize(n); p.src.resize(n); p.frame.resize(n); p.id.resize(n);
  std::vector<char> buf(kPlyVertexBytes << 16);
  for (size_t i = 0; i < n;) {
    const size_t m = std::min<size_t>(n - i, 1 << 16);
    if (!f.read(buf.data(), std::streamsize(m * kPlyVertexBytes))) throw std::runtime_error("cannot read " + file.string());
    for (size_t k = 0; k < m; k++, i++) {
      const char* b = &buf[k * kPlyVertexBytes];
      std::memcpy(&p.pos[i * 3], b, 12);
      std::memcpy(&p.w[i], b + 12, 4);
      p.src[i] = uint8_t(b[16]);
      std::memcpy(&p.frame[i], b + 17, 4);
      p.id[i] = uint32_t(i);
    }
  }
  return p;
}
double available_mb() {
  std::ifstream f("/proc/meminfo");
  std::string key, unit;
  double kb = 0;
  while (f >> key >> kb) { std::getline(f, unit); if (key == "MemAvailable:") return kb / 1024; }
  return 1e9;   // not known: try
}
template <class T> void put(std::ostream& o, const std::vector<T>& v) { o.write(reinterpret_cast<const char*>(v.data()), std::streamsize(v.size() * sizeof(T))); }
}  // namespace

int run_mesh(const Config& cfg, const MeshCmdOptions& o) {
  const auto t0 = std::chrono::steady_clock::now();
  ::setpriority(PRIO_PROCESS, 0, 10);   // whatever moves or measures meanwhile goes first
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) { std::cerr << "scanner: mesh: " << cf.string() << " not found: calibrate first\n"; return kExitNoCalib; }
  const CalibFile calib = load_calib(cf);
  if (!calib.turntable) { std::cerr << "scanner: mesh: no turntable calibration\n"; return kExitNoCalib; }
  mesh::Rig rig;
  const Rigid& axis = calib.turntable->rig_from_axis;
  for (int r = 0; r < 3; r++) {
    for (int c = 0; c < 3; c++) { rig.stereo_R[size_t(r * 3 + c)] = calib.model.R(r, c); rig.axis_R[size_t(r * 3 + c)] = axis.R(r, c); }
    rig.stereo_T[size_t(r)] = calib.model.T[r]; rig.axis_t[size_t(r)] = axis.t[r];
  }
  std::ifstream pf(o.scan / "poses.csv", std::ios::binary);
  if (!pf) { std::cerr << "scanner: mesh: no poses.csv in " << o.scan.string() << "\n"; return kExitFail; }
  std::stringstream csv;
  csv << pf.rdbuf();
  const mesh::Poses poses = mesh::read_poses(csv.str(), rig);

  std::error_code ec;
  // 80 bytes per point measured on 6 M points; smaller triangles on 3.7 M: 3.6 MB for each 1 / mm^2 more, with poisson 11 (0.1 mm: 1.4 GB)
  const double usual = o.poisson ? 0.27 : 0.2, finer = o.size > 0 ? std::max(0.0, 1 / (o.size * o.size) - 1 / (usual * usual)) : 0;
  const double need = double(fs::file_size(o.scan / "scan.ply", ec)) / double(kPlyVertexBytes) * 110 / 1e6 + 200 + finer * (o.poisson ? 18 : 6), have = available_mb();
  if (!ec && need > have) { std::cerr << "scanner: mesh: not enough memory: " << int(need) << " MB needed, " << int(have) << " MB free" << (o.size > 0 ? "; try a bigger mesh size" : "") << "\n"; return kExitFail; }
  mesh::Points p = read_scan(o.scan / "scan.ply");
  const uint32_t total = uint32_t(p.size());
  mesh::Options opt;
  opt.cut = o.cut; opt.reflections = o.reflections; opt.align = o.align; opt.poisson = o.poisson; opt.threads = o.threads;
  if (o.size > 0) mesh::set_size(opt, o.size);
  mesh::Alignment aligned;
  const mesh::Mesh m = mesh::build(p, poses, opt, [](const char* step) { std::cout << "mesh: " << step << std::endl; }, &aligned);
  std::vector<float> moves;   // per station: the turn (3 x 3, row by row) and the shift; then the grip
  for (const mesh::Move& a : aligned.moves) { moves.insert(moves.end(), a.R.begin(), a.R.end()); moves.insert(moves.end(), a.t.begin(), a.t.end()); }
  if (!moves.empty()) moves.push_back(float(aligned.grip));

  std::vector<uint8_t> kept((size_t(total) + 7) / 8);
  for (const uint32_t i : p.id) kept[i / 8] |= uint8_t(1u << (i % 8));
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
  const std::vector<uint32_t> head{total, uint32_t(p.size()), uint32_t(m.verts.size() / 3), uint32_t(m.tris.size() / 3), uint32_t(ms), uint32_t(aligned.moves.size())};
  const fs::path tmp = o.out.string() + ".part";
  {
    std::ofstream f(tmp, std::ios::binary | std::ios::trunc);
    f.write(kMeshMagic, 8);
    put(f, head); put(f, m.verts); put(f, m.tris); put(f, moves); put(f, kept);
    f.flush();
    if (!f) { fs::remove(tmp, ec); throw std::runtime_error("cannot write " + o.out.string()); }
  }
  fs::rename(tmp, o.out);
  std::cout << "mesh: " << p.size() << " of " << total << " points, " << m.tris.size() / 3 << " triangles, " << double(ms) / 1000 << " s" << std::endl;
  return kExitOk;
}
}  // namespace scanner
