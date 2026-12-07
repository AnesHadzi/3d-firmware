#include "camera/fake_camera.hpp"
#include "common/errors.hpp"
namespace scanner {
FakeCamera::FakeCamera(int cam_index, std::string id) : cam_(cam_index), id_(std::move(id)) {
  source_ = [](int, bool laser, bool led) { return Image16(16, 8, uint16_t((laser ? 1 : 0) + (led ? 2 : 0))); };
}
std::string FakeCamera::id() const { return id_; }
void FakeCamera::start(const CameraSettings& s) {
  std::lock_guard<std::mutex> l(m_);
  started_ = true; settings_ = s;
}
void FakeCamera::stop() {
  std::lock_guard<std::mutex> l(m_);
  started_ = false; q_.clear();
}
bool FakeCamera::started() const { std::lock_guard<std::mutex> l(m_); return started_; }
CameraSettings FakeCamera::settings() const { std::lock_guard<std::mutex> l(m_); return settings_; }

std::optional<Frame> FakeCamera::wait_frame(std::chrono::milliseconds timeout) {
  std::unique_lock<std::mutex> l(m_);
  if (!started_) throw HardwareError("fake camera " + id_ + " not started");
  if (throw_after_ >= 0 && returned_ >= throw_after_) throw HardwareError("fake camera " + id_ + " failed");
  if (!cv_.wait_for(l, timeout, [&] { return !q_.empty(); })) return std::nullopt;
  Frame f = std::move(q_.front());
  q_.pop_front();
  ++returned_;
  return f;
}
void FakeCamera::flush() { std::lock_guard<std::mutex> l(m_); q_.clear(); }

void FakeCamera::deliver(Frame f) {
  {
    std::lock_guard<std::mutex> l(m_);
    if (!started_ || dead_) return;
    ++delivered_;
    if (drop_every_ > 0 && delivered_ % drop_every_ == 0) return;
    f.cam = cam_;
    f.sequence = seq_++;
    q_.push_back(std::move(f));
  }
  cv_.notify_all();
}
void FakeCamera::trigger(int pulse, int64_t ts_ns, bool laser, bool led) {
  std::function<Image16(int, bool, bool)> src;
  { std::lock_guard<std::mutex> l(m_); src = source_; }
  Frame f;
  f.cam = cam_; f.ts_ns = ts_ns; f.img = src(pulse, laser, led);
  deliver(std::move(f));
}
void FakeCamera::set_drop_every(int n) { std::lock_guard<std::mutex> l(m_); drop_every_ = n; delivered_ = 0; }
void FakeCamera::set_dead(bool dead) { std::lock_guard<std::mutex> l(m_); dead_ = dead; }
void FakeCamera::set_throw_after(int frames) { std::lock_guard<std::mutex> l(m_); throw_after_ = frames; returned_ = 0; }
void FakeCamera::set_image_source(std::function<Image16(int, bool, bool)> f) {
  std::lock_guard<std::mutex> l(m_); source_ = std::move(f);
}
}  // namespace scanner
