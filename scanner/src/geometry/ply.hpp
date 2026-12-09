#pragma once
#include <filesystem>
#include <vector>
#include <opencv2/core.hpp>
namespace scanner {
struct ProfilePoint { cv::Vec3f X; float weight; uint8_t source; };  // source: 0 = cam0 only, 1 = cam1 only, 2 = both cameras
// Header comment that marks the source codes above (readers on the PC require it; older files lack it).
inline constexpr const char* kSourceComment = "comment source 0=cam0 1=cam1 2=both";
// Binary little-endian PLY: float x y z, float weight, uchar source. Writes a valid file for 0 points.
void write_ply(const std::filesystem::path& file, const std::vector<ProfilePoint>& pts);
std::vector<ProfilePoint> read_ply(const std::filesystem::path& file);   // for tests
}
