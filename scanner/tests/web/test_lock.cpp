#include <gtest/gtest.h>
#include "web/lock.hpp"
using namespace scanner::web;
using namespace std::chrono_literals;

namespace {
struct FakeClock {
  std::chrono::steady_clock::time_point t{};
  OwnerLock::Clock fn() { return [this] { return t; }; }
};
}  // namespace

TEST(OwnerLock, FreeLockIsAcquired) {
  FakeClock c;
  OwnerLock l(c.fn());
  EXPECT_FALSE(l.owner_info());
  EXPECT_FALSE(l.expired());
  EXPECT_TRUE(l.acquire_or_refresh("a", "10.0.0.1", "Chrome on macOS"));
  ASSERT_TRUE(l.owner_info());
  EXPECT_EQ(l.owner_info()->client_id, "a");
  EXPECT_EQ(l.owner_info()->ip, "10.0.0.1");
  EXPECT_EQ(l.owner_info()->agent, "Chrome on macOS");
  EXPECT_FALSE(l.owner_info()->since.empty());
}

TEST(OwnerLock, OwnedLockRejectsOthers) {
  FakeClock c;
  OwnerLock l(c.fn());
  ASSERT_TRUE(l.acquire_or_refresh("a", "ip", "x"));
  c.t += 9s;
  EXPECT_FALSE(l.acquire_or_refresh("b", "ip2", "y"));
  EXPECT_EQ(l.owner_info()->client_id, "a");
  EXPECT_TRUE(l.acquire_or_refresh("a", "ip", "x"));
}

TEST(OwnerLock, RefreshExtendsLease) {
  FakeClock c;
  OwnerLock l(c.fn());
  ASSERT_TRUE(l.acquire_or_refresh("a", "ip", "x"));
  const std::string since = l.owner_info()->since;
  c.t += 8s;
  ASSERT_TRUE(l.acquire_or_refresh("a", "ip", "x"));
  c.t += 8s;   // 16 s after acquiring, 8 s after the refresh
  EXPECT_FALSE(l.expired());
  EXPECT_FALSE(l.acquire_or_refresh("b", "ip", "y"));
  EXPECT_EQ(l.owner_info()->since, since);   // since = first acquisition
}

TEST(OwnerLock, ExpiresAfterTimeout) {
  FakeClock c;
  OwnerLock l(c.fn());
  ASSERT_TRUE(l.acquire_or_refresh("a", "ip", "x"));
  c.t += 10s;
  EXPECT_FALSE(l.expired());
  c.t += 1ms;
  EXPECT_TRUE(l.expired());
  EXPECT_FALSE(l.owner_info());   // an expired owner is no owner
  EXPECT_TRUE(l.release_if_expired());
  EXPECT_FALSE(l.expired());
  EXPECT_FALSE(l.release_if_expired());
}

TEST(OwnerLock, TakeoverAfterExpiry) {
  FakeClock c;
  OwnerLock l(c.fn());
  ASSERT_TRUE(l.acquire_or_refresh("a", "ip", "x"));
  c.t += 11s;
  EXPECT_FALSE(l.acquire_or_refresh("b", "ip2", "y"));   // only release_if_expired() ends a lease (it cancels jobs)
  EXPECT_FALSE(l.acquire_or_refresh("a", "ip", "x"));    // an expired owner cannot refresh either
  EXPECT_TRUE(l.release_if_expired());
  EXPECT_TRUE(l.acquire_or_refresh("b", "ip2", "y"));
  EXPECT_EQ(l.owner_info()->client_id, "b");
  EXPECT_FALSE(l.acquire_or_refresh("a", "ip", "x"));
}

TEST(OwnerLock, EmptyClientIdIsRejected) {
  OwnerLock l;
  EXPECT_FALSE(l.acquire_or_refresh("", "ip", "x"));
  EXPECT_FALSE(l.owner_info());
}
