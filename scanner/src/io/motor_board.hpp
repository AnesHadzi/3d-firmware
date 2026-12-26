#pragma once
#include <chrono>
#include <filesystem>
#include <string>
namespace scanner {
// The disc's turns during a scan (the steps and the way home): slower than the board's 90 deg/s, so that a light object
// does not creep on the disc.
constexpr double kScanTurnDegPerS = 20;
inline std::string scan_move_command(double deg) { return "MOVE " + std::to_string(deg) + " " + std::to_string(kScanTurnDegPerS); }
// The SKR Pico over USB serial: one line per command, one "OK ..." or "ERR ..." line per reply (pico/main.py).
class MotorBoard {
public:
  explicit MotorBoard(const std::filesystem::path& device);
  ~MotorBoard();
  MotorBoard(const MotorBoard&) = delete;
  MotorBoard& operator=(const MotorBoard&) = delete;
  std::string command(const std::string& line, std::chrono::milliseconds timeout);
  void send(const std::string& line);                 // no reply is read
  void write_bytes(const std::string& bytes);
  std::string read_until(const std::string& end, std::chrono::milliseconds timeout);   // includes `end`
private:
  int fd_ = -1;
  std::string buf_;
};
}  // namespace scanner
