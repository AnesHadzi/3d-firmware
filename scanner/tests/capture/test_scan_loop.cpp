#include <gtest/gtest.h>
#include <string>
#include "capture/scan_loop.hpp"
using namespace scanner;

TEST(ScanLoop, PoseScanMoveForEveryStation) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  EXPECT_EQ(scan_loop(2, {step('p'), step('s'), step('m')}), 0);
  EXPECT_EQ(log, "p0 s0 m0 p1 s1 m1 ");
}
TEST(ScanLoop, StopsAtTheFirstFailure) {
  std::string log;
  StationSteps s{[&](int k) { log += "p"; return k == 1 ? 1 : 0; }, [&](int) { log += "s"; return 0; }, [&](int) { log += "m"; return 0; }};
  EXPECT_EQ(scan_loop(12, s), 1);
  EXPECT_EQ(log, "psmp");
}

TEST(ScanLoop, TurnsHomeBeforeTheFirstStation) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  StationSteps s{step('p'), step('s'), step('m')};
  s.home = [&] { log += "home "; return 0; };
  EXPECT_EQ(scan_loop(2, s), 0);
  EXPECT_EQ(log, "home p0 s0 m0 p1 s1 m1 ");
  log.clear();
  s.home = [] { return 3; };
  EXPECT_EQ(scan_loop(2, s), 3);
  EXPECT_EQ(log, "");   // no home, no scan
}

TEST(ScanLoop, TiltsBeforeEveryFurtherTurn) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  StationSteps s{step('p'), step('s'), step('m')};
  s.tilt = step('t');
  s.turn_done = [&](int t) { log += "d" + std::to_string(t) + " "; };
  EXPECT_EQ(scan_loop(2, s, 2), 0);
  EXPECT_EQ(log, "p0 s0 m0 p1 s1 m1 d0 t1 p2 s2 m2 p3 s3 m3 d1 ");
  log.clear();
  s.tilt = [](int) { return 5; };
  EXPECT_EQ(scan_loop(2, s, 3), 5);
  EXPECT_EQ(log, "p0 s0 m0 p1 s1 m1 d0 ");   // the level turn is complete
}

TEST(ScanLoop, AnAngleCanBeSkippedAndTheRestLeftOut) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  StationSteps s{step('p'), step('s'), step('m')};
  s.tilt = [&](int t) { return t == 1 ? kSkipTurn : 0; };
  EXPECT_EQ(scan_loop(1, s, 3), 0);
  EXPECT_EQ(log, "p0 s0 m0 p2 s2 m2 ");
  log.clear();
  s.tilt = [&](int) { return kEndScan; };
  EXPECT_EQ(scan_loop(1, s, 3), 0);   // what was scanned so far is a good scan
  EXPECT_EQ(log, "p0 s0 m0 ");
}
