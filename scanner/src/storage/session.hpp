#pragma once
#include <filesystem>
#include <string>
#include <vector>
#include "camera/frame.hpp"
#include "common/config.hpp"
namespace scanner {
struct PairMeta { double exposure_us = 0, gain = 0, fps = 0; };
// The folder of one camera calibration: session.json (when, with which settings) and one folder per picture pair.
class Session {
public:
  static Session create(const std::filesystem::path& dir, const Config& cfg, const std::string& software_version);   // throws CaptureError if dir exists
  static Session open(const std::filesystem::path& dir);   // throws CaptureError without a session.json
  static Session open_or_create(const std::filesystem::path& dir, const Config& cfg, const std::string& software_version);
  const std::filesystem::path& dir() const { return dir_; }
  // Writes NNNN_calib_0/{cam0.png,cam1.png,pair.json}; NNNN counts up. Returns the folder.
  std::filesystem::path save_pair(const StereoPair& p, const PairMeta& m);
  std::vector<std::filesystem::path> pairs() const;   // the pairs' folders in the order they were taken
private:
  explicit Session(std::filesystem::path dir);
  std::filesystem::path dir_;
};
void write_png16(const std::filesystem::path& file, const Image16& img);   // values unchanged (0..1023)
// <dir>/<stem>_cam0.png and _cam1.png (dir is made if needed). Test record: the pictures the dots were found in.
// Throws, and writes nothing, when less than keep_free_gb is free: the scan needs that space more.
void write_stereo_png16(const std::filesystem::path& dir, const std::string& stem, const StereoPair& p, double keep_free_gb = 0);
inline constexpr double kKeepForScanGb = 0.12;   // for the pictures of a scan: room for the last points, the mesh and the pose of Home
Image16 read_png16(const std::filesystem::path& file);
double free_space_gb(const std::filesystem::path& p);
}
