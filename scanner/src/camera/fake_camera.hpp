#pragma once
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include "camera/camera.hpp"
namespace scanner {
// Test double for a triggered camera. A FakePulseSource (the "rig") delivers one frame to each attached
// FakeCamera per pulse. Thread-safe: the rig thread delivers, the capture thread waits.
class FakeCamera : public Camera {
public:
  explicit FakeCamera(int cam_index, std::string id = "fake");
  std::string id() const override;
  void start(const CameraSettings& s) override;
  void stop() override;
  // Throws HardwareError if not started or after set_throw_after(n) frames were returned.
  std::optional<Frame> wait_frame(std::chrono::milliseconds timeout) override;
  void flush() override;
  void deliver(Frame f);                 // called by the rig; honors dead / drop_every / not started
  void set_drop_every(int n);            // drop every n-th delivered frame (0 = never)
  void set_dead(bool dead);              // never delivers
  void set_throw_after(int frames);      // wait_frame throws HardwareError after this many more frames (-1 = never)
  // Image for a pulse. Default: 16x8 constant image, value = laser*1 + led*2 (so pixel (0,0) encodes the pins).
  void set_image_source(std::function<Image16(int pulse, bool laser, bool led)> f);
  bool started() const;
  // Rig entry point: renders the image for this pulse and delivers it with the given timestamp.
  void trigger(int pulse, int64_t ts_ns, bool laser, bool led);
  int cam_index() const { return cam_; }
  CameraSettings settings() const;       // last settings passed to start()
private:
  int cam_; std::string id_;
  mutable std::mutex m_; std::condition_variable cv_;
  std::deque<Frame> q_;
  bool started_ = false, dead_ = false;
  int drop_every_ = 0, delivered_ = 0, throw_after_ = -1, returned_ = 0;
  uint32_t seq_ = 0;
  CameraSettings settings_;
  std::function<Image16(int, bool, bool)> source_;
};
}  // namespace scanner
