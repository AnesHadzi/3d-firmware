#pragma once
#include <chrono>
#include <optional>
#include <string>
#include "camera/frame.hpp"
namespace scanner {
// rotate_deg: frames leave the camera turned clockwise by this much (0, 90, 180, 270). The IMX296 registers only flip
// (mirror), they cannot turn the image by 90 deg, so the camera classes do it on the pixels.
struct CameraSettings { double gain = 1.0; int buffers = 8; int rotate_deg = 0; };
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
