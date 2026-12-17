#include <gtest/gtest.h>
#include <cstring>
#include <stdexcept>
#include "common/image.hpp"
using namespace scanner;
TEST(Image16, ConstructAndAt) {
  Image16 img(4, 3, 7);
  EXPECT_EQ(img.width, 4); EXPECT_EQ(img.height, 3);
  EXPECT_EQ(img.data.size(), 12u);
  EXPECT_FALSE(img.empty());
  EXPECT_EQ(img.at(3, 2), 7);
  img.at(1, 2) = 900;
  EXPECT_EQ(img.data[2 * 4 + 1], 900);
  EXPECT_TRUE(Image16().empty());
}
TEST(Image16, FromR16HonorsStride) {
  const int w = 5, h = 3; const size_t stride = 16;   // > w*2
  std::vector<uint8_t> buf(stride * h, 0xFF);          // padding bytes are garbage
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      uint16_t v = uint16_t(((y * 300 + x * 100) & 1023) << 6);
      std::memcpy(&buf[y * stride + x * 2], &v, 2);
    }
  auto img = from_r16(buf.data(), w, h, stride);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) EXPECT_EQ(img.at(x, y), (y * 300 + x * 100) & 1023);
}
