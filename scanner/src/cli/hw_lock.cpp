#include "cli/hw_lock.hpp"
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>
#include "common/errors.hpp"
namespace scanner {
HwLock::HwLock(const std::filesystem::path& file) {
  fd_ = ::open(file.c_str(), O_RDONLY | O_CREAT | O_CLOEXEC, 0664);   // flock needs no write access
  if (fd_ < 0) throw HardwareError("cannot open lock file " + file.string() + ": " + std::strerror(errno));
  if (::flock(fd_, LOCK_EX | LOCK_NB) != 0) {
    const int err = errno;
    ::close(fd_);
    fd_ = -1;
    if (err == EWOULDBLOCK) throw HwBusyError();
    throw HardwareError("cannot lock " + file.string() + ": " + std::strerror(err));
  }
}
HwLock::~HwLock() {
  if (fd_ >= 0) ::close(fd_);   // closing the only descriptor releases the flock
}
}  // namespace scanner
