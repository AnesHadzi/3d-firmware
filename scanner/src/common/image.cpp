#include <algorithm>
#include "common/image.hpp"
#include <cstring>
#include <stdexcept>
namespace scanner {
Image16::Image16(int w, int h, uint16_t fill)
    : width(w), height(h), data(size_t(w > 0 ? w : 0) * size_t(h > 0 ? h : 0), fill) {}

Image16 from_r16(const uint8_t* buf, int width, int height, size_t stride_bytes) {
  Image16 img(width, height);
  for (int y = 0; y < height; ++y) {
    // One bulk copy per row: the buffer is a dma-buf mapping (uncached on the Pi), where reading it two bytes at
    // a time is many times slower than a burst copy. The shift then runs on cached memory.
    uint16_t* dst = img.data.data() + size_t(y) * width;
    std::memcpy(dst, buf + size_t(y) * stride_bytes, size_t(width) * 2);   // little-endian host
    for (int x = 0; x < width; ++x) dst[x] = uint16_t(dst[x] >> 6);
  }
  return img;
}
}
