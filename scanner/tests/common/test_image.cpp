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
TEST(Image16, RotateClockwise) {
  Image16 a(3, 2);                       // rows: 1 2 3 / 4 5 6
  for (int i = 0; i < 6; ++i) a.data[i] = uint16_t(i + 1);
  auto r90 = rotate_cw(a, 90);           // 2 columns x 3 rows: 4 1 / 5 2 / 6 3
  ASSERT_EQ(r90.width, 2); ASSERT_EQ(r90.height, 3);
  const uint16_t e90[] = {4, 1, 5, 2, 6, 3};
  for (int i = 0; i < 6; ++i) EXPECT_EQ(r90.data[i], e90[i]);
  auto r180 = rotate_cw(a, 180);
  ASSERT_EQ(r180.width, 3);
  const uint16_t e180[] = {6, 5, 4, 3, 2, 1};
  for (int i = 0; i < 6; ++i) EXPECT_EQ(r180.data[i], e180[i]);
  auto r270 = rotate_cw(a, 270);         // 3 / 6 ... : 3 6 / 2 5 / 1 4
  const uint16_t e270[] = {3, 6, 2, 5, 1, 4};
  for (int i = 0; i < 6; ++i) EXPECT_EQ(r270.data[i], e270[i]);
  EXPECT_EQ(rotate_cw(rotate_cw(a, 90), 270).data, a.data);
  EXPECT_EQ(rotate_cw(a, 0).data, a.data);
  EXPECT_THROW(rotate_cw(a, 45), std::invalid_argument);
}

