#pragma once
#include <filesystem>
#include <vector>
#include <opencv2/core.hpp>
namespace scanner {
struct ProfilePoint { cv::Vec3f X; float weight; uint8_t source; };  // source: 1 = one camera, 2 = both
// Binary little-endian PLY: float x y z, float weight, uchar source. Writes a valid file for 0 points.
void write_ply(const std::filesystem::path& file, const std::vector<ProfilePoint>& pts);
std::vector<ProfilePoint> read_ply(const std::filesystem::path& file);   // for tests
}
