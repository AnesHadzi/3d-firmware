#include "io/motor_board.hpp"
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include "common/errors.hpp"
namespace scanner {
MotorBoard::MotorBoard(const std::filesystem::path& device) {
  fd_ = ::open(device.c_str(), O_RDWR | O_NOCTTY | O_CLOEXEC);
  if (fd_ < 0) throw HardwareError("motor board " + device.string() + ": " + std::strerror(errno) + " (is its USB cable connected?)");
  termios t{};
  if (tcgetattr(fd_, &t) == 0) {
    cfmakeraw(&t);
    cfsetspeed(&t, B115200);
    tcsetattr(fd_, TCSANOW, &t);
  }
  tcflush(fd_, TCIOFLUSH);
}
MotorBoard::~MotorBoard() { if (fd_ >= 0) ::close(fd_); }
void MotorBoard::write_bytes(const std::string& s) {
  for (size_t done = 0; done < s.size();) {
    const ssize_t n = ::write(fd_, s.data() + done, s.size() - done);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) throw HardwareError("motor board: write failed (unplugged?)");
    done += size_t(n);
  }
}
std::string MotorBoard::read_until(const std::string& end, std::chrono::milliseconds timeout) {
  const auto t_end = std::chrono::steady_clock::now() + timeout;
  for (;;) {
    if (const size_t i = buf_.find(end); i != std::string::npos) {
      std::string out = buf_.substr(0, i + end.size());
      buf_.erase(0, i + end.size());
      return out;
    }
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(t_end - std::chrono::steady_clock::now()).count();
    if (left <= 0) throw HardwareError("motor board: no answer");
    pollfd p{fd_, POLLIN, 0};
    if (::poll(&p, 1, int(left)) <= 0) continue;
    char tmp[256];
    const ssize_t n = ::read(fd_, tmp, sizeof tmp);
    if (n <= 0) throw HardwareError("motor board: read failed (unplugged?)");
    buf_.append(tmp, size_t(n));
  }
}
void MotorBoard::send(const std::string& line) { write_bytes(line + "\n"); }
std::string MotorBoard::command(const std::string& line, std::chrono::milliseconds timeout) {
  // Replies nobody read (to send(): a move and its STOP) must not pass for this command's reply.
  tcflush(fd_, TCIFLUSH);
  buf_.clear();
  send(line);
  const auto t_end = std::chrono::steady_clock::now() + timeout;
  for (;;) {   // other lines (a boot banner) are skipped
    std::string r = read_until("\n", std::chrono::duration_cast<std::chrono::milliseconds>(t_end - std::chrono::steady_clock::now()));
    while (!r.empty() && (r.back() == '\n' || r.back() == '\r')) r.pop_back();
    if (r.rfind("OK", 0) == 0) return r.size() > 3 ? r.substr(3) : "";
    if (r.rfind("ERR", 0) == 0) throw HardwareError("motor board: " + (r.size() > 4 ? r.substr(4) : r));
  }
}
}  // namespace scanner
