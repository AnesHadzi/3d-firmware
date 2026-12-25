#pragma once
#include <filesystem>
#include <string>
#include "camera/frame.hpp"
#include "common/config.hpp"
namespace scanner {
enum class FrameType { Calib, LaserOn, LaserOff, Marker, Snapshot };
const char* to_string(FrameType t);   // "calib", "laser_on", "laser_off", "marker", "snapshot"
struct PairMeta { FrameType type = FrameType::Calib; int step = -1; int index = 0; double exposure_us = 0, gain = 0, fps = 0; };
class Session {
public:
  // Creates <root>/<YYYY-MM-DD_HHMM>_<name>/session.json and writes <root>/../current_session.
  static Session create(const std::filesystem::path& root, const std::string& name, const Config& cfg, const std::string& software_version);
  static Session open(const std::filesystem::path& dir);
  static Session current(const std::filesystem::path& root);       // throws CaptureError if none
  // Makes an existing session (dir with session.json) the current one: writes <root>/../current_session.
  static void select(const std::filesystem::path& root, const std::filesystem::path& dir);
  static std::filesystem::path current_file(const std::filesystem::path& root);   // <root>/../current_session
  const std::filesystem::path& dir() const { return dir_; }
  // Writes NNNN_<type>[_stepKKK]_<index>/{cam0.png,cam1.png,pair.json}; NNNN increments. Returns the folder.
  std::filesystem::path save_pair(const StereoPair& p, const PairMeta& m);
private:
  explicit Session(std::filesystem::path dir);
  std::filesystem::path dir_;
};
void write_png16(const std::filesystem::path& file, const Image16& img);   // values unchanged (0..1023)
// <dir>/<stem>_cam0.png and _cam1.png (dir is made if needed). Test record: the pictures the dots were found in.
void write_stereo_png16(const std::filesystem::path& dir, const std::string& stem, const StereoPair& p);
Image16 read_png16(const std::filesystem::path& file);
double free_space_gb(const std::filesystem::path& p);
}
