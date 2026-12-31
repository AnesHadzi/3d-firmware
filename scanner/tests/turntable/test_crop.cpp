#include <gtest/gtest.h>
#include <limits>
#include "turntable/crop.hpp"
using namespace scanner;
TEST(Crop, TheDiscIsNotStored) {
  TurntableConfig t;
  EXPECT_FALSE(in_scan(70, 0, 0.23, t));   // the disc as it measures
  EXPECT_FALSE(in_scan(70, 0, 0.5, t));
  EXPECT_TRUE(in_scan(70, 0, 0.9, t));
  EXPECT_TRUE(in_scan(0, 0, 40, t));
  EXPECT_FALSE(in_scan(101, 0, 40, t));
  EXPECT_FALSE(in_scan(0, 0, 251, t));
  EXPECT_FALSE(in_scan(0, 0, std::numeric_limits<double>::quiet_NaN(), t));
  t.drop_disc_mm = 0;                      // as before
  EXPECT_TRUE(in_scan(70, 0, 0.23, t));
  EXPECT_TRUE(in_scan(70, 0, -0.9, t));
  EXPECT_FALSE(in_scan(70, 0, -1.1, t));
}
