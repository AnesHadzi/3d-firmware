#pragma once
#include <chrono>
#include <filesystem>
#include <string>
namespace scanner {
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
