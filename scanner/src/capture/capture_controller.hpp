#pragma once
#include <atomic>
#include <filesystem>
#include <mutex>
#include <functional>
#include <vector>
#include "camera/camera.hpp"
#include "common/config.hpp"
#include "io/output_pin.hpp"
#include "io/pulse_source.hpp"
#include "stereo/pairer.hpp"
#include "storage/session.hpp"
namespace scanner {
struct GrabResult { std::vector<StereoPair> pairs; PairerStats stats; };
class CaptureController {
public:
  CaptureController(Camera& cam0, Camera& cam1, PulseSource& pulses, OutputPin& laser, OutputPin& led, const CaptureConfig& cfg);
  ~CaptureController();   // all off
  void start_cameras();   // starts both cameras (gain from cfg)
  // Starts pulses, collects n pairs, stops pulses. Throws CaptureError after 2n+5 pulse periods without n pairs,
  // or naming the camera that delivered nothing within frame_timeout_ms. Laser/LED states are not changed here.
  GrabResult grab(int n, double exposure_us = 0);   // exposure_us 0 = cfg.exposure_us
  // Continuous capture for scan: starts pulses and hands every pair to on_pair until it returns false or all_off()
  // is called (then throws CaptureError("shutting down")). With laser = true the laser is on from before the first
  // pulse until the stream ends, however it ends; the LED is not touched.
  // Throws CaptureError if a camera delivers nothing within frame_timeout_ms (at start or later).
  PairerStats stream(const std::function<bool(StereoPair&&)>& on_pair, bool laser = false, double exposure_us = 0);   // exposure_us 0 = cfg.exposure_us
  StereoPair snapshot(bool laser, bool led);
  std::filesystem::path calib_pair(Session& s);
  // N laser-on, N laser-off, N LED pairs (N = cfg.frames_per_set unless n > 0). Returns saved folders.
  std::vector<std::filesystem::path> stop_set(Session& s, int step, int n = 0);
  // Laser off, LED off, pulses stopped, and latches shutdown: afterwards every capture action throws
  // CaptureError("shutting down") without switching anything on. Safe to call from another thread (signal watcher).
  void all_off() noexcept;
private:
  void switch_off() noexcept;                 // all off without latching (end of each action)
  void set_pins(bool laser, bool led);        // stops pulses, then sets pins; throws if shut down
  void start_pulses(double exposure_us = 0);                        // throws if shut down
  void stop_pulses() noexcept;
  void check_running() const;                 // throws CaptureError("shutting down") once latched
  Camera &c0_, &c1_; PulseSource& pulses_; OutputPin &laser_, &led_; CaptureConfig cfg_;
  std::mutex hw_m_;                           // serializes every pin / pulse write with the latch
  std::atomic<bool> shutdown_{false};
};
}
