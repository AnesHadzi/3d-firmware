#pragma once
// From the points of a scan to a mesh: stations fitted to each other if asked, reflections and stray points out, a distance grid, surface nets, faces made even.
// Standard C++ only: no camera, file or web code in this folder. The same method as web/{align,reflect,filter,mesh}.js: change both, and compare on real scans.
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>
#include "mesh/rigid.hpp"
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
struct Station { uint32_t first_frame = 0, frames = 0; double tilt_x = 0, tilt_y = 0; };   // the tilt of the disc, degrees
struct Poses {
  std::vector<float> cams;           // per frame: camera 0 and camera 1 in the disc's frame (6 values), NaN without a pose
  std::vector<Station> stations;     // runs of frames with the same pose
};
Poses read_poses(const std::string& csv, const Rig& rig);   // the text of poses.csv; a cut off last line is ignored

struct Options {
  bool align = false;                // fit the stations to each other first
  double cut = 1.5;                  // mm above the disc: below is dropped
  bool reflections = true;
  double voxel = 0.4, trunc = 1.0;   // the coarse grid, mm (web/app.js MESH_STYLES real: change both). 0.3 opens holes between sparse laser lines
  double fine = 0.2;                 // band of the grid with half the voxel, mm: wider rounds edges, 0.15 loses surface
  double min_hits = 1, max_std = 0.75, trust = 1;
  uint32_t min_triangles = 100;
  bool poisson = false;              // the surface by poisson() instead of surface()
  double poisson_cell = 0.27;        // its grid, mm: 0.2 brings the grain back and takes twice the time, 0.35 rounds edges
  double poisson_reach = 0.45;       // the points around a point that give its direction, mm
  double poisson_far = 0.4;          // surface further from every point is invented: dropped, mm
  int rounds = 5;                    // flatten
  double angle = 10, limit = 0.1;
  int threads = 4;
};
// Another size of the triangles, mm, than the usual 0.2 (poisson: 0.27); web/app.js meshOptions has the same numbers. Smaller triangles show
// more of the grain, so the band is wider and the faces are flattened more. Set o.poisson first.
void set_size(Options& o, double mm);
struct Mesh { std::vector<float> verts; std::vector<uint32_t> tris; };
using Progress = std::function<void(const char* step)>;   // called when a step begins

struct Alignment {
  std::vector<Move> moves;           // per station: what its points and cameras are moved by, on top of the pose from the dots
  double grip = 0;                   // how far the surface moves along its normals for the turn or move of 1 mm that shows least: near 0 for a round or flat object
};
Alignment align_stations(const Points& p, const Poses& poses, int threads);
void move_stations(Points& p, Poses& poses, const std::vector<Move>& moves, int threads);
void drop_reflections(Points& p, const Poses& poses, int threads);
void filter(Points& p, double cut, int threads);                    // disc, stray points, lonely dim points, specks
Mesh surface(const Points& p, const std::vector<float>& cams, const Options& o);   // both grids and the surface between them, small parts dropped
Mesh poisson(const Points& p, const std::vector<float>& cams, const Options& o);   // instead of surface(): one closed surface through all points, cut back to where points are; no copy of it in web/
void drop_small_parts(Mesh& m, uint32_t least);
void flatten(Mesh& m, const Options& o);
// All of it. p becomes the processed points; with o.align the points are moved, `aligned` tells how.
Mesh build(Points& p, Poses poses, const Options& o = {}, const Progress& progress = {}, Alignment* aligned = nullptr);
}  // namespace scanner::mesh
