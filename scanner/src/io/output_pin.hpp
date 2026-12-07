#pragma once
#include <memory>
#include <string>
namespace scanner {
class OutputPin {
public:
  virtual ~OutputPin() = default;
  virtual void set(bool on) = 0;
  virtual bool get() const = 0;
};
class FakePin : public OutputPin {
public:
  void set(bool on) override { state_ = on; ++writes_; }
  bool get() const override { return state_; }
  int writes() const { return writes_; }
private:
  bool state_ = false; int writes_ = 0;
};
// libgpiod v2 line on the chip whose label equals chip_label; initial state off. Only built with SCANNER_WITH_GPIOD.
std::unique_ptr<OutputPin> make_gpiod_pin(const std::string& chip_label, int line, const std::string& consumer);
}
