#include "io/trigger_mode.hpp"
#include <fstream>
#include <string>
#include "common/errors.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
const char* kHint = "add 'options imx296 trigger_mode=1' to /etc/modprobe.d/imx296.conf and reboot, "
                    "or run as root";
}
bool trigger_mode_enabled(const fs::path& param) {
  std::ifstream in(param);
  if (!in) return false;
  std::string s;
  in >> s;
  return !s.empty() && s != "0" && s != "N" && s != "n";
}

void ensure_trigger_mode(const fs::path& param) {
  if (!fs::exists(param))
    throw HardwareError(param.string() + " not found (imx296 driver not loaded?): " + kHint);
  if (trigger_mode_enabled(param)) return;
  {
    std::ofstream out(param, std::ios::trunc);
    if (out) out << "1\n";
    out.flush();
    if (!out) throw HardwareError("cannot write 1 to " + param.string() + " (permission denied?): " + kHint);
  }
  if (!trigger_mode_enabled(param))
    throw HardwareError("trigger mode still off after writing " + param.string() + ": " + kHint);
}
}  // namespace scanner
