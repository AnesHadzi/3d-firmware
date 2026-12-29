#pragma once
// From the points of a scan to a mesh: reflections and stray points out, a distance grid, surface nets, faces made even.
// Standard C++ only: no camera, file or web code in this folder. The same method as web/{reflect,filter,mesh}.js: change both, and compare on real scans.
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
namespace scanner::mesh {
struct Points {
  std::vector<float> pos;            // x y z in the disc's frame, mm
  std::vector<float> w;
  std::vector<uint8_t> src;          // 2 = both cameras
  std::vector<uint32_t> frame;
  std::vector<uint8_t> col;          // r g b, or empty
  std::vector<uint32_t> id;          // the point's number in the scan, or empty
  size_t size() const { return w.size(); }
};
void keep_only(Points& p, const std::vector<uint8_t>& keep, int threads);   // drops the points with keep 0, the order stays

struct Rig {   // calib.json: cam1 = R cam0 + T; the turntable axis' frame in cam0's
  std::array<double, 9> stereo_R{}, axis_R{};
  std::array<double, 3> stereo_T{}, axis_t{};
};
struct Station { uint32_t first_frame = 0, frames = 0; };
struct Poses {
  std::vector<float> cams;           // per frame: camera 0 and camera 1 in the disc's frame (6 values), NaN without a pose
  std::vector<Station> stations;     // runs of frames with the same pose
};
Poses read_poses(const std::string& csv, const Rig& rig);   // the text of poses.csv; a cut off last line is ignored

struct Options {
  double cut = 1.5;                  // mm above the disc: below is dropped
  bool reflections = true;
  double voxel = 0.4, trunc = 1.0;   // the coarse grid, mm
  double fine = 0.4;                 // band of the grid with half the voxel, mm
  double min_hits = 1, max_std = 0.75, trust = 1;
  uint32_t min_triangles = 100;
  int rounds = 5;                    // flatten
  double angle = 10, limit = 0.1;
  int threads = 4;
};
struct Mesh { std::vector<float> verts; std::vector<uint32_t> tris; };
using Progress = std::function<void(const char* step)>;   // called when a step begins

void drop_reflections(Points& p, const Poses& poses, int threads);
void filter(Points& p, double cut, int threads);                    // disc, stray points, lonely dim points, specks
Mesh surface(const Points& p, const std::vector<float>& cams, const Options& o);   // both grids and the surface between them, small parts dropped
void flatten(Mesh& m, const Options& o);
// All of it. p becomes the processed points.
Mesh build(Points& p, const Poses& poses, const Options& o = {}, const Progress& progress = {});
}  // namespace scanner::mesh
