#include "web/lock.hpp"
#include "web/iso_time.hpp"
namespace scanner::web {
OwnerLock::OwnerLock(Clock clock, std::chrono::milliseconds timeout) : clock_(std::move(clock)), timeout_(timeout) {}

bool OwnerLock::expired_locked() const { return owner_ && clock_() - last_seen_ > timeout_; }

bool OwnerLock::acquire_or_refresh(const std::string& client_id, const std::string& ip, const std::string& agent) {
  if (client_id.empty()) return false;
  std::lock_guard<std::mutex> g(mu_);
  // An expired lease is only ended by release_if_expired(), the path that cancels the old owner's job.
  if (owner_ && (expired_locked() || owner_->client_id != client_id)) return false;
  if (!owner_) owner_ = Owner{client_id, ip, agent, iso8601_now()};
  last_seen_ = clock_();
  return true;
}

std::optional<OwnerLock::Owner> OwnerLock::owner_info() const {
  std::lock_guard<std::mutex> g(mu_);
  if (!owner_ || expired_locked()) return std::nullopt;
  return owner_;
}

bool OwnerLock::expired() const {
  std::lock_guard<std::mutex> g(mu_);
  return expired_locked();
}

bool OwnerLock::release_if_expired() {
  std::lock_guard<std::mutex> g(mu_);
  if (!expired_locked()) return false;
  owner_.reset();
  return true;
}
}  // namespace scanner::web
