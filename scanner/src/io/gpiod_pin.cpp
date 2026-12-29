#include "io/output_pin.hpp"
#include <gpiod.h>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <string>
#include "common/errors.hpp"
namespace scanner {
namespace {
// One output line requested from a libgpiod v2 chip. The request owns its own fd, so the chip is closed after requesting.
class GpiodPin : public OutputPin {
public:
  GpiodPin(gpiod_line_request* req, unsigned offset, std::string name) : req_(req), offset_(offset), name_(std::move(name)) {}
  ~GpiodPin() override {
    gpiod_line_request_set_value(req_, offset_, GPIOD_LINE_VALUE_INACTIVE);
    gpiod_line_request_release(req_);
  }
  void set(bool on) override {
    if (gpiod_line_request_set_value(req_, offset_, on ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE) < 0)
      throw HardwareError("cannot set " + name_);
    state_ = on;
  }
  bool get() const override { return state_; }
private:
  gpiod_line_request* req_; unsigned offset_; std::string name_; bool state_ = false;
};

}  // namespace

std::string find_gpio_chip(const std::string& label) {
  std::string seen;
  std::error_code ec;
  for (std::filesystem::directory_iterator it("/dev", ec), end; !ec && it != end; it.increment(ec)) {
    const std::string path = it->path().string();
    if (it->path().filename().string().rfind("gpiochip", 0) != 0 || !gpiod_is_gpiochip_device(path.c_str())) continue;
    gpiod_chip* chip = gpiod_chip_open(path.c_str());
    if (!chip) {
      seen += (seen.empty() ? "" : ", ") + path + " (cannot open: " + std::strerror(errno) + ")";
      continue;
    }
    gpiod_chip_info* info = gpiod_chip_get_info(chip);
    const std::string chip_label = info ? gpiod_chip_info_get_label(info) : "";
    if (info) gpiod_chip_info_free(info);
    gpiod_chip_close(chip);
    if (chip_label == label) return path;
    seen += (seen.empty() ? "" : ", ") + path + "=" + chip_label;
  }
  throw HardwareError("no GPIO chip labeled '" + label + "' (found: " + (seen.empty() ? "none" : seen) + ")");
}

std::unique_ptr<OutputPin> make_gpiod_pin(const std::string& chip_label, int line, const std::string& consumer) {
  const std::string path = find_gpio_chip(chip_label);
  gpiod_chip* chip = gpiod_chip_open(path.c_str());
  if (!chip) throw HardwareError("cannot open " + path + ": " + std::strerror(errno));
  const unsigned offset = unsigned(line);
  gpiod_line_settings* ls = gpiod_line_settings_new();
  gpiod_line_config* lc = gpiod_line_config_new();
  gpiod_request_config* rc = gpiod_request_config_new();
  gpiod_line_request* req = nullptr;
  if (ls && lc && rc) {
    gpiod_line_settings_set_direction(ls, GPIOD_LINE_DIRECTION_OUTPUT);
    gpiod_line_settings_set_output_value(ls, GPIOD_LINE_VALUE_INACTIVE);
    gpiod_request_config_set_consumer(rc, consumer.c_str());
    if (gpiod_line_config_add_line_settings(lc, &offset, 1, ls) == 0) req = gpiod_chip_request_lines(chip, rc, lc);
  }
  if (rc) gpiod_request_config_free(rc);
  if (lc) gpiod_line_config_free(lc);
  if (ls) gpiod_line_settings_free(ls);
  gpiod_chip_close(chip);
  const std::string name = path + " line " + std::to_string(line) + " (" + consumer + ")";
  if (!req) throw HardwareError("cannot request GPIO " + name + " as output (in use or no permission?)");
  return std::make_unique<GpiodPin>(req, offset, name);
}
}  // namespace scanner
