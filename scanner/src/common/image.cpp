#include "common/image.hpp"
#include <cstring>
namespace scanner {
Image16::Image16(int w, int h, uint16_t fill)
    : width(w), height(h), data(size_t(w > 0 ? w : 0) * size_t(h > 0 ? h : 0), fill) {}

Image16 from_r16(const uint8_t* buf, int width, int height, size_t stride_bytes) {
  Image16 img(width, height);
  for (int y = 0; y < height; ++y) {
    const uint8_t* row = buf + size_t(y) * stride_bytes;
    for (int x = 0; x < width; ++x) {
      uint16_t v;
      std::memcpy(&v, row + size_t(x) * 2, 2);   // little-endian host
      img.at(x, y) = uint16_t(v >> 6);
    }
  }
  return img;
}
}
