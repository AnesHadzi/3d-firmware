#pragma once
#include <filesystem>
#include <fstream>
#include <vector>
#include "laser/peaks.hpp"
namespace scanner {
// The pixels around the laser line, of every picture of a scan (capture.save_lines): with them the line can be searched again on a
// computer, in another way or with other settings. One file per station, station_NNNNNN.bin (its first frame),
// in capture.lines_dir; <scan>/laser_lines is a link to it.
// File: "LSTRIP1\n", u8 kStripHalf, u8 axis (0 rows, 1 cols), u16 image width, u16 image height, then blocks: u32 frame, u8 camera,
// u8 0, u16 pieces, and per piece u16 line, u16 first pixel, u8 Reason of the line, u8 pixels, u8 k and the pixels, packed: each
// is the difference to the one before (the first to 0), d -> 2d or -2d-1, in a Rice code, lowest bit first (filled up to a whole byte):
// v >> k ones and a zero, then the k low bits of v; 12 or more ones: 12 ones, then v in 11 bits. A line has more than one piece where the laser jumps (the pixels beside its neighbors' laser
// are kept too, the smoothing over the lines takes them in) and where it has a second bright spot (Split).
// The pixels are the camera's own, room light included: the station's picture without the laser is in laser_off/. Little endian.
inline constexpr int kStripHalf = 12, kStripPixels = 2 * kStripHalf + 1;
inline constexpr int kStripNear = 4;   // lines this near to a kept one are kept too: peaks.steger_along up to 1.33 needs no more
struct StripLine { uint16_t line = 0, start = 0; Reason reason = Reason::NoLaser; std::vector<uint16_t> px; };
struct StripBlock { uint32_t frame = 0; int cam = 0; std::vector<StripLine> lines; };
struct StripFile { int width = 0, height = 0; LineAxis axis = LineAxis::Rows; std::vector<StripBlock> blocks; };

class LineStripWriter {
public:
  LineStripWriter(const std::filesystem::path& file, int width, int height, LineAxis axis);   // throws CaptureError
  // skip: one entry per line, 1 = not wanted (the empty disc); empty = every line with a laser. Single bright spots (noise) are left out. room: the picture without the laser, may be nullptr. Throws CaptureError.
  void add(uint32_t frame, int cam, const Image16& img, const Image16* room, const Peaks& pk, const std::vector<uint8_t>& skip);
  size_t bytes() const { return bytes_; }
private:
  std::ofstream f_;
  std::vector<uint8_t> buf_;
  int width_, height_;
  size_t bytes_ = 0;
};
// For a new scan: takes the link <scan>/laser_lines of the last one away and, if lines_dir is given, removes the station files of the
// last scan there (nothing else) and makes the link again. Throws CaptureError.
void start_line_strips(const std::filesystem::path& scan_dir, const std::filesystem::path& lines_dir);
StripFile read_line_strips(const std::filesystem::path& file);   // throws CaptureError; a block cut off at the end is left out
// The picture for find_peaks: where nothing was saved it is the one without the laser (laser_off/, also find_peaks' laser_off), or 0.
Image16 strip_image(const StripFile& f, const StripBlock& b, const Image16* room);
}
