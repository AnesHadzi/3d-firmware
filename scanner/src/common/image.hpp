#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
namespace scanner {
// 10-bit sensor image, values 0..1023, row-major, sensor orientation.
struct Image16 {
  int width = 0, height = 0;
  std::vector<uint16_t> data;            // size width*height
  Image16() = default;
  Image16(int w, int h, uint16_t fill = 0);
  uint16_t& at(int x, int y) { return data[size_t(y) * width + x]; }
  uint16_t at(int x, int y) const { return data[size_t(y) * width + x]; }
  bool empty() const { return data.empty(); }
};
// Convert a libcamera R16 buffer (10-bit value << 6, LSB zero padding) with the given stride in bytes.
Image16 from_r16(const uint8_t* buf, int width, int height, size_t stride_bytes);
// Turn the image clockwise by deg (0, 90, 180 or 270; anything else throws std::invalid_argument). 90/270 swap width and height.
Image16 rotate_cw(const Image16& in, int deg);
}
