#include "capture/capture_controller.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include "common/errors.hpp"
namespace scanner {
namespace {
using clock = std::chrono::steady_clock;


std::string stats_text(const PairerStats& s, int got0, int got1) {
  char buf[200];
  std::snprintf(buf, sizeof buf, "frames cam0=%d cam1=%d, pairs=%d, dropped cam0=%d cam1=%d, max |dt|=%.1f us",
                got0, got1, s.pairs, s.dropped0, s.dropped1, double(s.max_abs_dt_ns) / 1000.0);
  return buf;
}
}  // namespace

double effective_fps(double fps, double exposure_us) {
  if (!(fps > 0) || !(exposure_us > 0)) return fps;
  return std::min(fps, 1e6 / (exposure_us + kFrameMarginUs));
}

CaptureController::CaptureController(Camera& cam0, Camera& cam1, PulseSource& pulses, OutputPin& laser, OutputPin& led, const CaptureConfig& cfg)
    : c0_(cam0), c1_(cam1), pulses_(pulses), laser_(laser), led_(led), cfg_(cfg) {}

CaptureController::~CaptureController() { all_off(); }

namespace {
// Calls a noexcept member on scope exit: stop_pulses on every exit from grab(), switch_off on every exit from a
// capture action (laser off, LED off, pulses stopped).
struct ExitCall { CaptureController* c; void (CaptureController::*f)() noexcept; ~ExitCall() { (c->*f)(); } };
}  // namespace

void CaptureController::check_running() const {
  if (shutdown_.load()) throw CaptureError("shutting down");
}
void CaptureController::set_pins(bool laser, bool led) {
  std::lock_guard<std::mutex> l(hw_m_);
  check_running();
  pulses_.stop();               // pins switch only while the pulses are stopped
  laser_.set(laser);
  led_.set(led);
}
double CaptureController::fps_for(double exposure_us) const {
  return effective_fps(cfg_.fps, exposure_us > 0 ? exposure_us : cfg_.exposure_us);
}
void CaptureController::start_pulses(double exposure_us) {
  std::lock_guard<std::mutex> l(hw_m_);
  check_running();
  const double exp = exposure_us > 0 ? exposure_us : cfg_.exposure_us;
  const double fps = fps_for(exp);
  if (fps < cfg_.fps && exp != warned_exposure_us_) {   // once per exposure, not once per grab
    std::fprintf(stderr, "capture: exposure %.0f us does not fit %.0f fps, using %.1f fps\n", exp, cfg_.fps, fps);
    warned_exposure_us_ = exp;
  }
  pulses_.start(fps, exp);
}
void CaptureController::stop_pulses() noexcept {
  std::lock_guard<std::mutex> l(hw_m_);
  try { pulses_.stop(); } catch (...) {}
}

void CaptureController::start_cameras() {
  CameraSettings s;
  s.gain = cfg_.gain;
  c0_.start(s);
  try { c1_.start(s); }
  catch (...) { c0_.stop(); throw; }
}

void CaptureController::use_gain(double gain) {
  if (gain == cfg_.gain) return;
  cfg_.gain = gain;
  c0_.stop();
  c1_.stop();
  start_cameras();
}

GrabResult CaptureController::grab(int n, double exposure_us) {
  if (n <= 0) throw CaptureError("grab: number of pairs must be > 0");
  if (!(cfg_.fps > 0)) throw CaptureError("grab: fps must be > 0");
  Camera* cams[2] = {&c0_, &c1_};
  c0_.flush();
  c1_.flush();
  Pairer pairer(int64_t(cfg_.pair_tolerance_us) * 1000);
  pairer.reset();
  GrabResult res;
  int got[2] = {0, 0};

  const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(1.0 / fps_for(exposure_us)));
  const auto limit = (2 * n + 5) * period;                        // 2n+5 pulse periods
  const auto frame_timeout = std::chrono::milliseconds(cfg_.frame_timeout_ms);
  // Wait slice when nothing is queued: short against the frame period, so neither camera's queue starves.
  auto slice = std::chrono::duration_cast<std::chrono::milliseconds>(period / 4);
  slice = std::clamp(slice, std::chrono::milliseconds(1), std::chrono::milliseconds(20));

  start_pulses(exposure_us);
  ExitCall guard{this, &CaptureController::stop_pulses};
  const auto t0 = clock::now();
  auto t_first = clock::time_point::max();                         // when both cameras have delivered a frame
  int next = 0;

  auto handle = [&](int i, Frame&& f) {
    f.cam = i;
    ++got[i];
    if (t_first == clock::time_point::max() && got[0] > 0 && got[1] > 0) t_first = clock::now();
    pairer.push(std::move(f));
  };

  while (int(res.pairs.size()) < n) {
    check_running();            // all_off() from another thread ends the capture at once
    bool any = false;
    for (int i = 0; i < 2; ++i)
      while (auto f = cams[i]->wait_frame(std::chrono::milliseconds(0))) { handle(i, std::move(*f)); any = true; }
    if (!any) {
      if (auto f = cams[next]->wait_frame(slice)) handle(next, std::move(*f));
      next ^= 1;
    }
    while (int(res.pairs.size()) < n) {
      auto p = pairer.pop();
      if (!p) break;
      res.pairs.push_back(std::move(*p));
    }
    if (int(res.pairs.size()) >= n) break;

    const auto now = clock::now();
    if (now - t0 >= frame_timeout && (got[0] == 0 || got[1] == 0)) {
      std::string which = got[0] == 0 && got[1] == 0 ? "cam0 and cam1" : got[0] == 0 ? "cam0" : "cam1";
      throw CaptureError("no frames from " + which + " within " + std::to_string(cfg_.frame_timeout_ms) +
                         " ms: check trigger wiring / trigger mode (" + stats_text(pairer.stats(), got[0], got[1]) + ")");
    }
    // The first frames may lag the first pulse by pipeline latency (bounded by frame_timeout_ms, after which
    // a silent camera is reported above): count the 2n+5 periods from when both cameras have delivered.
    const auto ref = std::min(t_first, t0 + frame_timeout);
    if (now - ref >= limit)
      throw CaptureError("only " + std::to_string(res.pairs.size()) + " of " + std::to_string(n) + " pairs after " +
                         std::to_string(2 * n + 5) + " pulse periods: " + stats_text(pairer.stats(), got[0], got[1]));
  }
  res.stats = pairer.stats();
  return res;
}

PairerStats CaptureController::stream(const std::function<bool(StereoPair&&)>& on_pair, bool laser, double exposure_us, bool keep_laser) {
  if (!(cfg_.fps > 0)) throw CaptureError("stream: fps must be > 0");
  Camera* cams[2] = {&c0_, &c1_};
  c0_.flush();
  c1_.flush();
  Pairer pairer(int64_t(cfg_.pair_tolerance_us) * 1000);
  pairer.reset();
  const auto period = std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(1.0 / fps_for(exposure_us)));
  const auto frame_timeout = std::chrono::milliseconds(cfg_.frame_timeout_ms);
  auto slice = std::chrono::duration_cast<std::chrono::milliseconds>(period / 4);
  slice = std::clamp(slice, std::chrono::milliseconds(1), std::chrono::milliseconds(20));

  // The laser stays on for the whole stream (switching it per frame or per scan step is too slow); every exit path
  // (callback stops, camera stall, all_off) turns it off again together with the pulses.
  ExitCall off{this, &CaptureController::switch_off};
  if (laser) set_pins(true, false);
  start_pulses(exposure_us);
  const auto t0 = clock::now();
  auto last_pair = t0;       // a stalled camera ends the scan with an error instead of hanging
  int got[2] = {0, 0};
  int next = 0;
  auto handle = [&](int i, Frame&& f) { f.cam = i; ++got[i]; pairer.push(std::move(f)); };

  for (;;) {
    check_running();
    bool any = false;
    for (int i = 0; i < 2; ++i)
      while (auto f = cams[i]->wait_frame(std::chrono::milliseconds(0))) { handle(i, std::move(*f)); any = true; }
    if (!any) {
      if (auto f = cams[next]->wait_frame(slice)) handle(next, std::move(*f));
      next ^= 1;
    }
    while (auto p = pairer.pop()) {
      last_pair = clock::now();
      if (!on_pair(std::move(*p))) {
        if (keep_laser) off.f = &CaptureController::stop_pulses;
        return pairer.stats();
      }
    }
    if (clock::now() - last_pair >= frame_timeout) {
      std::string which = got[0] == 0 && got[1] == 0 ? "cam0 and cam1" : got[0] == 0 ? "cam0" : got[1] == 0 ? "cam1" : "a camera";
      throw CaptureError("no new pair from " + which + " within " + std::to_string(cfg_.frame_timeout_ms) +
                         " ms: check trigger wiring / trigger mode (" + stats_text(pairer.stats(), got[0], got[1]) + ")");
    }
  }
}

StereoPair CaptureController::snapshot(bool laser, bool led) {
  ExitCall off{this, &CaptureController::switch_off};
  set_pins(laser, led);
  return std::move(grab(1).pairs.front());
}

StereoPair CaptureController::laser_off(double exposure_us) {
  constexpr int kSkip = 4, kMean = 8;   // the first frames may still carry the light from before; the mean has a third of one frame's noise
  ExitCall off{this, &CaptureController::switch_off};
  set_pins(false, false);
  GrabResult g = grab(kSkip + kMean, exposure_us);
  StereoPair out = std::move(g.pairs.back());
  g.pairs.pop_back();
  auto mean = [&](Frame StereoPair::* f) {
    Image16& to = (out.*f).img;
    std::vector<uint16_t> sum = to.data;   // 8 x 1023 fits
    for (size_t i = kSkip; i < g.pairs.size(); ++i) {
      const std::vector<uint16_t>& v = (g.pairs[i].*f).img.data;
      if (v.size() != sum.size()) throw CaptureError("laser_off: the frames differ in size");
      for (size_t k = 0; k < sum.size(); ++k) sum[k] = uint16_t(sum[k] + v[k]);
    }
    for (size_t k = 0; k < sum.size(); ++k) to.data[k] = uint16_t((sum[k] + kMean / 2) / kMean);
  };
  mean(&StereoPair::f0);
  mean(&StereoPair::f1);
  return out;
}

namespace {
void check_free_space(const Session& s, double min_gb) {
  const double gb = free_space_gb(s.dir());
  if (gb < min_gb) {
    char buf[64];
    std::snprintf(buf, sizeof buf, "%.2f GB free, need %.2f GB", gb, min_gb);
    throw CaptureError("not enough free space in " + s.dir().string() + ": " + buf);
  }
}
}  // namespace

std::filesystem::path CaptureController::calib_pair(Session& s) {
  check_free_space(s, cfg_.min_free_gb);
  ExitCall off{this, &CaptureController::switch_off};
  set_pins(false, cfg_.led_for_calib);
  GrabResult r = grab(1, cfg_.calib_exposure_us);   // the board is static: expose longer than for the laser line
  return s.save_pair(r.pairs.front(), {cfg_.calib_exposure_us, cfg_.gain, fps_for(cfg_.calib_exposure_us)});
}

void CaptureController::switch_off() noexcept {
  std::lock_guard<std::mutex> l(hw_m_);
  try { pulses_.stop(); } catch (...) {}
  try { laser_.set(false); } catch (...) {}
  try { led_.set(false); } catch (...) {}
}

void CaptureController::all_off() noexcept {
  shutdown_.store(true);        // set before taking the lock: a grab() loop stops at its next check
  switch_off();                 // under hw_m_: no set_pins / start_pulses can interleave, and none can follow
}
}  // namespace scanner
