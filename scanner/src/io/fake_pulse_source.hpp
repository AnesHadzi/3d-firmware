#pragma once
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include "camera/fake_camera.hpp"
#include "io/output_pin.hpp"
#include "io/pulse_source.hpp"
namespace scanner {
// Test double for the trigger PWM: a thread that "pulses" at fps, triggering one frame on each FakeCamera.
// Pulse k (counted over the object's lifetime) has timestamp k * 1e9/fps on cam0 and that + skew_ns on cam1;
// the image source sees the laser/LED pin states at the pulse.
class FakePulseSource : public PulseSource {
public:
  FakePulseSource(FakeCamera& c0, FakeCamera& c1, const OutputPin& laser, const OutputPin& led);
  ~FakePulseSource() override;
  void start(double fps, double exposure_us) override;  // spawns a thread pulsing at fps until stop(); first pulse immediately
  void stop() override;                                 // idempotent; joins the thread (no frames after it returns)
  bool running() const;
  int pulses() const;                                   // total pulses sent
  double last_exposure_us() const { return last_exposure_us_; }   // exposure of the latest start()
  double last_fps() const { return last_fps_; }                   // rate of the latest start()
  int starts() const;                                   // number of start() calls that began pulsing
  int64_t skew_ns = 20000;                              // cam1 timestamp offset
private:
  void run(double fps);
  FakeCamera &c0_, &c1_; const OutputPin &laser_, &led_;
  std::thread th_; std::mutex m_; std::condition_variable cv_;
  bool stop_req_ = false; std::atomic<bool> running_{false};
  std::atomic<int> pulses_{0}, starts_{0};
  std::atomic<double> last_exposure_us_{0}, last_fps_{0};
};
}  // namespace scanner
