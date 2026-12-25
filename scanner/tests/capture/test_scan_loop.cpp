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

TEST(ScanLoop, ChecksTheStationAfterItsScanAndBeforeTheMove) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  EXPECT_EQ(scan_loop(2, {step('p'), step('s'), step('m'), [&](int k) { log += "c" + std::to_string(k) + " "; }}), 0);
  EXPECT_EQ(log, "p0 s0 c0 m0 p1 s1 c1 m1 ");
}

TEST(ScanLoop, AfterTheLastTurnTheDiscPositionIsMeasuredOnceMore) {
  std::string log;
  auto step = [&](char c) { return [&log, c](int k) { log += c + std::to_string(k) + " "; return 0; }; };
  StationSteps s{step('p'), step('s'), step('m')};
  s.finish = [&] { log += "end "; };
  EXPECT_EQ(scan_loop(2, s), 0);
  EXPECT_EQ(log, "p0 s0 m0 p1 s1 m1 end ");
  log.clear();
  s.scan = [](int) { return 3; };
  EXPECT_EQ(scan_loop(2, s), 3);
  EXPECT_EQ(log, "p0 ");   // a failed scan measures nothing more
}
