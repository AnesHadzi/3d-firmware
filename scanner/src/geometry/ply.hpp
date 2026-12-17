#pragma once
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
namespace scanner {
// One triangulated laser point in the rig frame (mm). source: 0 = cam0 only, 1 = cam1 only, 2 = both cameras.
// frame: index of the pair it came from (scan frame number; 0 for per-stop profiles). u, v: its pixel in the first
// camera that saw it (cam0, or cam1 for source 1).
// color: red green blue (a mono camera gives r = g = b = gray; an RGB camera fills all three). Black when not colored.
struct ProfilePoint { cv::Vec3f X; float weight; uint8_t source; uint32_t frame = 0; float u = 0, v = 0; std::array<uint8_t, 3> color{}; };
// Header comment that marks the source codes above (readers on the PC require it; older files lack it).
inline constexpr const char* kSourceComment = "comment source 0=cam0 1=cam1 2=both";
// Binary little-endian PLY: float x y z weight, uchar source, uint frame, float u v, uchar red green blue. Writes a valid file for 0 points.
// read_ply also accepts files without the frame/u/v/color properties (older stops).
std::string ply_bytes(const std::vector<ProfilePoint>& pts);   // header + body in memory
void write_ply(const std::filesystem::path& file, const std::vector<ProfilePoint>& pts);
std::vector<ProfilePoint> read_ply(const std::filesystem::path& file);

// A PLY that grows while a scan runs and is a valid file after every flush (also after a crash): the header carries
// a fixed-width vertex count that is patched after each append, so a reader never sees a count beyond the data.
// Bytes per vertex in the files written here: x y z weight (float), source (uchar), frame (uint), u v (float), rgb (uchar).
constexpr size_t kPlyVertexBytes = 4 * sizeof(float) + 1 + sizeof(uint32_t) + 2 * sizeof(float) + 3;
class PlyAppender {
public:
  explicit PlyAppender(const std::filesystem::path& file);   // creates the file with 0 points
  void append(const std::vector<ProfilePoint>& pts);          // body first, then the count; flushed
  // Rewrites vertices already in the file (index < count()), flushed once.
  void update(const std::vector<std::pair<size_t, ProfilePoint>>& pts);
  size_t count() const { return n_; }
private:
  std::fstream f_; std::filesystem::path file_; std::streamoff count_pos_ = 0, body_pos_ = 0; size_t n_ = 0;
};
}
