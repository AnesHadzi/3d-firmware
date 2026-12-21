#include "io/fake_pulse_source.hpp"
#include <chrono>
#include <cmath>
#include <string>
#include "common/errors.hpp"
namespace scanner {
FakePulseSource::FakePulseSource(FakeCamera& c0, FakeCamera& c1, const OutputPin& laser, const OutputPin& led)
    : c0_(c0), c1_(c1), laser_(laser), led_(led) {}
FakePulseSource::~FakePulseSource() { stop(); }

void FakePulseSource::start(double fps, double exposure_us) {
  if (!(fps > 0) || !std::isfinite(fps)) throw HardwareError("invalid frame rate " + std::to_string(fps));
  if (!(exposure_us < 1e6 / fps - 100.0)) throw HardwareError("exposure must be < period - 100 us");
  stop();
  last_exposure_us_ = exposure_us;
  last_fps_ = fps;
  { std::lock_guard<std::mutex> l(m_); stop_req_ = false; }
  running_ = true;
  ++starts_;
  th_ = std::thread([this, fps] { run(fps); });
}

void FakePulseSource::stop() {
  { std::lock_guard<std::mutex> l(m_); stop_req_ = true; }
  cv_.notify_all();
  if (th_.joinable()) th_.join();
  running_ = false;
}

bool FakePulseSource::running() const { return running_; }
int FakePulseSource::pulses() const { return pulses_; }
int FakePulseSource::starts() const { return starts_; }

void FakePulseSource::run(double fps) {
  using clock = std::chrono::steady_clock;
  const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(1.0 / fps));
  const double period_ns = 1e9 / fps;
  const auto t0 = clock::now();
  for (int k = 0;; ++k) {
    {
      std::unique_lock<std::mutex> l(m_);
      if (cv_.wait_until(l, t0 + k * period, [&] { return stop_req_; })) return;
    }
    const int pulse = pulses_++;
    const int64_t ts = int64_t(std::llround(pulse * period_ns));
    const bool laser = laser_.get(), led = led_.get();
    c0_.trigger(pulse, ts, laser, led);
    c1_.trigger(pulse, ts + skew_ns, laser, led);
  }
}
}  // namespace scanner
