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
Image16 rotate_cw(const Image16& in, int deg) {
  if (deg != 0 && deg != 90 && deg != 180 && deg != 270) throw std::invalid_argument("rotate_cw: deg must be 0, 90, 180 or 270");
  if (deg == 0) return in;
  const int w = in.width, h = in.height;
  Image16 out = (deg == 180) ? Image16(w, h) : Image16(h, w);
  constexpr int B = 32;   // tiles: both the read and the write stay inside a few cache lines
  for (int y0 = 0; y0 < h; y0 += B)
    for (int x0 = 0; x0 < w; x0 += B) {
      const int y1 = std::min(y0 + B, h), x1 = std::min(x0 + B, w);
      for (int y = y0; y < y1; ++y)
        for (int x = x0; x < x1; ++x) {
          if (deg == 90) out.at(h - 1 - y, x) = in.at(x, y);          // (x, y) -> (h-1-y, x)
          else if (deg == 180) out.at(w - 1 - x, h - 1 - y) = in.at(x, y);
          else out.at(y, w - 1 - x) = in.at(x, y);                    // 270: (x, y) -> (y, w-1-x)
        }
    }
  return out;
}
}
