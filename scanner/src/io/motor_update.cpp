#include "io/motor_update.hpp"
#include <fstream>
#include <iterator>
#include <thread>
#include "common/errors.hpp"
#include "io/motor_board.hpp"
namespace scanner {
using namespace std::chrono_literals;
std::string firmware_version(const std::string& source) {
  const std::string key = "VERSION = \"";
  const size_t a = source.find(key);
  if (a == std::string::npos) return "";
  const size_t b = source.find('"', a + key.size());
  return b == std::string::npos ? "" : source.substr(a + key.size(), b - a - key.size());
}
namespace {
std::string ping(MotorBoard& board) {
  try { return board.command("PING", 1500ms); } catch (const HardwareError&) { return ""; }   // no main.py yet
}
void run_raw(MotorBoard& board, const std::string& code) {   // one statement block in the raw REPL
  board.write_bytes(code + "\x04\n");
  board.read_until("OK", 3s);
  board.read_until("\x04", 5s);                              // stdout
  const std::string err = board.read_until("\x04", 5s);      // stderr
  board.read_until(">", 3s);
  if (err.size() > 1) throw HardwareError("motor board update: " + err.substr(0, err.size() - 1));
}
std::string py_bytes(const std::string& s) {
  static const char* hex = "0123456789abcdef";
  std::string o = "b'";
  for (const unsigned char c : s) { o += "\\x"; o += hex[c >> 4]; o += hex[c & 15]; }
  return o + "'";
}
}  // namespace
bool ensure_firmware(const std::filesystem::path& device, const std::filesystem::path& source_file) {
  std::ifstream in(source_file, std::ios::binary);
  const std::string source((std::istreambuf_iterator<char>(in)), {});
  const std::string want = firmware_version(source);
  if (want.empty()) throw HardwareError("no VERSION in " + source_file.string());
  MotorBoard board(device);
  if (ping(board) == "scanner-pico " + want) return false;
  board.write_bytes("\r\x03\x03\n");   // ctrl-C: stop main.py
  std::this_thread::sleep_for(200ms);
  board.write_bytes("\r\x01\n");       // ctrl-A: raw REPL
  board.read_until("raw REPL; CTRL-B to exit\r\n>", 3s);
  run_raw(board, "import os\nf=open('main.new','wb')");
  for (size_t i = 0; i < source.size(); i += 128) run_raw(board, "f.write(" + py_bytes(source.substr(i, 128)) + ")");
  run_raw(board, "f.close()\nos.rename('main.new','main.py')");   // the old firmware stays until here
  board.write_bytes("\x02\n");         // back to the friendly REPL
  std::this_thread::sleep_for(100ms);
  board.write_bytes("\x04\n");         // soft reset: main.py starts
  std::this_thread::sleep_for(1500ms);
  if (ping(board) != "scanner-pico " + want) throw HardwareError("motor board update: the new firmware does not answer");
  return true;
}
}  // namespace scanner
