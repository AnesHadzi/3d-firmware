#pragma once
#include <chrono>
#include <optional>
#include <string>
#include "camera/frame.hpp"
namespace scanner {
struct CameraSettings { double gain = 1.0; int buffers = 8; };
// One triggered camera. Frames arrive only when the trigger pulses.
class Camera {
public:
  virtual ~Camera() = default;
  virtual std::string id() const = 0;
  virtual void start(const CameraSettings& s) = 0;   // throws HardwareError
  virtual void stop() = 0;                           // idempotent, noexcept in practice
  // Next completed frame or nullopt on timeout. Throws HardwareError if the camera entered an error state.
  virtual std::optional<Frame> wait_frame(std::chrono::milliseconds timeout) = 0;
  virtual void flush() = 0;                          // drop all queued frames
};
}
