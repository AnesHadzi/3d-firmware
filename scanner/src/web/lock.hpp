#pragma once
#include <chrono>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
namespace scanner::web {
// Single-user ownership of the web UI: the first client becomes the owner; the lease ends `timeout` after the
// owner's last request. Thread-safe.
class OwnerLock {
public:
  using Clock = std::function<std::chrono::steady_clock::time_point()>;
  struct Owner { std::string client_id, ip, agent, since; };   // since: ISO 8601, first acquisition
  explicit OwnerLock(Clock clock = [] { return std::chrono::steady_clock::now(); },
                     std::chrono::milliseconds timeout = std::chrono::seconds(10));
  // True if client_id owns the lock afterwards: takes it if free, refreshes it if owned and not expired. An expired
  // owner blocks everybody until release_if_expired() (which the server follows with cancelling the job).
  bool acquire_or_refresh(const std::string& client_id, const std::string& ip, const std::string& agent);
  std::optional<Owner> owner_info() const;   // nullopt if free or expired
  bool expired() const;                      // an owner exists whose lease has run out
  bool release_if_expired();                 // drops an expired owner; true if one was dropped
private:
  bool expired_locked() const;
  Clock clock_;
  std::chrono::milliseconds timeout_;
  mutable std::mutex mu_;
  std::optional<Owner> owner_;
  std::chrono::steady_clock::time_point last_seen_{};
};
}  // namespace scanner::web
