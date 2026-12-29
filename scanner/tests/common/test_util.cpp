#include <gtest/gtest.h>
#include <filesystem>
#include <unistd.h>
#include "common/errors.hpp"
#include "common/util.hpp"
namespace fs = std::filesystem;
using namespace scanner;

TEST(Util, WriteFileMakesItsFolderAndReplacesTheWholeFile) {
  const fs::path dir = fs::temp_directory_path() / ("util_" + std::to_string(::getpid()));
  const fs::path f = dir / "a/b.txt";
  write_file(f, "one two");
  EXPECT_EQ(read_file(f), "one two");
  write_file(f, std::string("x\0y", 3));
  EXPECT_EQ(read_file(f), std::string("x\0y", 3));
  EXPECT_EQ(std::distance(fs::directory_iterator(dir / "a"), fs::directory_iterator()), 1);   // nothing left beside it
  EXPECT_THROW(write_file(dir / "a/b.txt/c", ""), CaptureError);   // a file stands where the folder should be
  fs::remove_all(dir);
}
TEST(Util, ReadingWhatIsNotThereGivesNothing) {
  EXPECT_EQ(read_file("/nonexistent/x"), "");
  EXPECT_EQ(read_word("/nonexistent/x"), "");
}
TEST(Util, ReadWordTakesTheFirstWord) {
  const fs::path f = fs::temp_directory_path() / ("util_word_" + std::to_string(::getpid()));
  write_file(f, "  16666 ns\n");
  EXPECT_EQ(read_word(f), "16666");
  fs::remove(f);
}
TEST(Util, LocalTimeTakesAFormatAndATime) {
  ::setenv("TZ", "UTC", 1);
  ::tzset();
  EXPECT_EQ(local_time("%Y-%m-%d_%H%M%S", std::chrono::system_clock::time_point{} + std::chrono::seconds(86399)), "1970-01-01_235959");
  EXPECT_EQ(local_time("%Y").size(), 4u);
}
TEST(Util, TrimTakesWhiteSpaceAndNulsOffBothEnds) {
  EXPECT_EQ(trim(" \t a b \n"), "a b");
  EXPECT_EQ(trim(std::string("Raspberry Pi 5\0", 15)), "Raspberry Pi 5");   // as the device tree ends its texts
  EXPECT_EQ(trim("  "), "");
}
TEST(Util, MedianOfAnEvenNumberIsBetweenTheMiddleTwo) {
  EXPECT_DOUBLE_EQ(median({}), 0);
  EXPECT_DOUBLE_EQ(median({3}), 3);
  EXPECT_DOUBLE_EQ(median({9, 1, 4}), 4);
  EXPECT_DOUBLE_EQ(median({9, 1, 4, 5}), 4.5);
}
