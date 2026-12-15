#include "camera/libcamera_camera.hpp"
#include <cerrno>
#include <cstring>
#include <iostream>
#include <linux/dma-buf.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <libcamera/libcamera.h>
#include "common/errors.hpp"
#include "common/image.hpp"
namespace scanner {
namespace lc = libcamera;
namespace {
constexpr int kWidth = 1456, kHeight = 1088;

void dmabuf_sync(int fd, uint64_t flags) {
  if (fd < 0) return;
  dma_buf_sync s{};
  s.flags = flags;
  while (::ioctl(fd, DMA_BUF_IOCTL_SYNC, &s) < 0 && (errno == EINTR || errno == EAGAIN)) {}
}
}  // namespace

LibcameraCamera::LibcameraCamera(std::shared_ptr<lc::CameraManager> cm, std::shared_ptr<lc::Camera> cam, int cam_index)
    : cm_(std::move(cm)), cam_(std::move(cam)), index_(cam_index) {
  if (!cam_) throw HardwareError("cam" + std::to_string(index_) + ": no camera");
  if (cam_->acquire() < 0)
    throw HardwareError(tag() + ": cannot acquire (in use by another process, e.g. another scanner or rpicam app?)");
}

LibcameraCamera::~LibcameraCamera() {
  try { stop(); } catch (...) {}
  cam_->release();
  cam_.reset();   // before cm_ (declared earlier) is released
}

std::string LibcameraCamera::id() const { return cam_->id(); }
std::string LibcameraCamera::tag() const { return "cam" + std::to_string(index_) + " (" + cam_->id() + ")"; }

void LibcameraCamera::start(const CameraSettings& s) {
  rotate_deg_ = s.rotate_deg;
  if (started_) stop();
  try {
    config_ = cam_->generateConfiguration({lc::StreamRole::Raw});
    if (!config_ || config_->empty()) throw HardwareError(tag() + ": no raw stream configuration");
    config_->sensorConfig = lc::SensorConfiguration();
    config_->sensorConfig->bitDepth = 10;
    config_->sensorConfig->outputSize = lc::Size(kWidth, kHeight);
    lc::StreamConfiguration& sc = config_->at(0);
    sc.pixelFormat = lc::formats::R16;
    sc.size = lc::Size(kWidth, kHeight);
    sc.bufferCount = unsigned(s.buffers > 0 ? s.buffers : 8);
    if (config_->validate() == lc::CameraConfiguration::Invalid)
      throw HardwareError(tag() + ": raw configuration R16 1456x1088 10-bit is invalid");
    if (sc.pixelFormat != lc::formats::R16)
      throw HardwareError(tag() + ": raw format adjusted to " + sc.pixelFormat.toString() + ", need R16");
    if (sc.size != lc::Size(kWidth, kHeight))
      throw HardwareError(tag() + ": raw size adjusted to " + sc.size.toString() + ", need 1456x1088");
    if (cam_->configure(config_.get()) < 0) throw HardwareError(tag() + ": configure failed");
    stream_ = sc.stream();
    width_ = int(sc.size.width);
    height_ = int(sc.size.height);
    stride_ = sc.stride;
    if (stride_ < size_t(width_) * 2)
      throw HardwareError(tag() + ": stride " + std::to_string(stride_) + " < width*2");

    alloc_ = std::make_unique<lc::FrameBufferAllocator>(cam_);
    if (alloc_->allocate(stream_) < 0) throw HardwareError(tag() + ": cannot allocate buffers");
    for (const std::unique_ptr<lc::FrameBuffer>& buf : alloc_->buffers(stream_)) {
      // image.cpp pattern: map each distinct dmabuf fd once over max(offset + length).
      std::map<int, size_t> lens;
      for (const auto& p : buf->planes()) {
        if (p.offset == lc::FrameBuffer::Plane::kInvalidOffset) throw HardwareError(tag() + ": invalid plane offset");
        lens[p.fd.get()] = std::max(lens[p.fd.get()], size_t(p.offset) + p.length);
      }
      std::map<int, uint8_t*> bases;
      for (const auto& [fd, len] : lens) {
        void* a = ::mmap(nullptr, len, PROT_READ, MAP_SHARED, fd, 0);
        if (a == MAP_FAILED) throw HardwareError(tag() + ": mmap failed: " + std::strerror(errno));
        mmaps_.emplace_back(a, len);
        bases[fd] = static_cast<uint8_t*>(a);
      }
      const auto& p0 = buf->planes().front();
      Mapping m{bases[p0.fd.get()] + p0.offset, p0.length, p0.fd.get()};
      if (!m.addr || m.length < stride_ * size_t(height_ - 1) + size_t(width_) * 2)
        throw HardwareError(tag() + ": buffer too small for 1456x1088 at the configured stride");
      planes_[buf.get()] = m;
      std::unique_ptr<lc::Request> req = cam_->createRequest();
      if (!req || req->addBuffer(stream_, buf.get()) < 0) throw HardwareError(tag() + ": cannot create request");
      requests_.push_back(std::move(req));
    }
    cam_->requestCompleted.connect(this, &LibcameraCamera::on_complete);

    lc::ControlList ctrls;
#ifdef LIBCAMERA_HAS_LIBCAMERA_VENDOR_CONTROLS_EXPOSURE_TIME_MODE
    ctrls.set(lc::controls::ExposureTimeMode, int32_t(lc::controls::ExposureTimeModeManual));
#else
    ctrls.set(lc::controls::AeEnable, false);
#endif
#ifdef LIBCAMERA_HAS_LIBCAMERA_VENDOR_CONTROLS_ANALOGUE_GAIN_MODE
    ctrls.set(lc::controls::AnalogueGainMode, int32_t(lc::controls::AnalogueGainModeManual));
#endif
    ctrls.set(lc::controls::AnalogueGain, float(s.gain));
    {
      std::lock_guard<std::mutex> l(m_);
      q_.clear();
      ready_.clear();
      running_ = true;
      error_ = false;
      worker_msg_.clear();
      last_seq_ = -1;
    }
    worker_ = std::thread(&LibcameraCamera::convert_loop, this);
    if (cam_->start(&ctrls) < 0) throw HardwareError(tag() + ": start failed");
    streaming_ = true;
    started_ = true;
    for (auto& r : requests_)
      if (cam_->queueRequest(r.get()) < 0) throw HardwareError(tag() + ": cannot queue request");
  } catch (...) {
    stop();
    throw;
  }
}

void LibcameraCamera::stop() {
  {
    std::lock_guard<std::mutex> l(m_);
    running_ = false;
  }
  cv_.notify_all();
  if (worker_.joinable()) worker_.join();
  if (streaming_) {
    cam_->stop();   // completes pending requests as cancelled (ignored: running_ is false)
    streaming_ = false;
  }
  cam_->requestCompleted.disconnect(this, &LibcameraCamera::on_complete);
  {
    std::lock_guard<std::mutex> l(m_);
    q_.clear();
    ready_.clear();
    error_ = false;
  }
  requests_.clear();
  unmap_all();
  if (alloc_ && stream_) alloc_->free(stream_);
  alloc_.reset();
  stream_ = nullptr;
  config_.reset();
  started_ = false;
}

void LibcameraCamera::unmap_all() {
  for (auto& [a, len] : mmaps_) ::munmap(a, len);
  mmaps_.clear();
  planes_.clear();
}

void LibcameraCamera::on_complete(lc::Request* req) {
  std::lock_guard<std::mutex> l(m_);
  if (!running_) return;
  if (req->status() == lc::Request::RequestCancelled) {   // hardware timeout: camera is in Error state
    error_ = true;
    cv_.notify_all();
    return;
  }
  const lc::FrameBuffer* buf = req->findBuffer(stream_);
  const uint32_t seq = buf ? buf->metadata().sequence : 0;
  int64_t ts = req->metadata().get(lc::controls::SensorTimestamp).value_or(0);
  if (ts == 0 && buf) ts = int64_t(buf->metadata().timestamp);
  if (last_seq_ >= 0 && int64_t(seq) > last_seq_ + 1) gaps_ += long(int64_t(seq) - last_seq_ - 1);
  last_seq_ = seq;
  q_.push_back({req, ts, seq});
  cv_.notify_all();
}

void LibcameraCamera::requeue(lc::Request* req) {
  req->reuse(lc::Request::ReuseBuffers);
  if (streaming_ && cam_->queueRequest(req) < 0) std::cerr << "warning: " << tag() << ": cannot requeue request\n";
}

// Converts one completed request into a frame on the worker thread (copying 3 MB out of the dma-buf takes ~11 ms on
// the Pi, so each camera converts on its own thread). Requeues the request. nullopt: unusable frame, dropped.
std::optional<Frame> LibcameraCamera::convert(const Done& d) {
    lc::FrameBuffer* buf = d.req->findBuffer(stream_);
    auto it = buf ? planes_.find(buf) : planes_.end();
    if (it == planes_.end()) { requeue(d.req); throw HardwareError(tag() + ": completed request without a mapped buffer"); }
    const lc::FrameMetadata& md = buf->metadata();
    const size_t need = stride_ * size_t(height_ - 1) + size_t(width_) * 2;   // last byte from_r16 reads
    // FrameStartup frames (control convergence after start) carry valid raw data: with fixed gain and the exposure set by
    // the trigger pulse they are kept, so a one-pair snapshot does not lose its first pulses.
    const bool usable = md.status == lc::FrameMetadata::FrameSuccess || md.status == lc::FrameMetadata::FrameStartup;
    if (!usable || md.planes().empty() || md.planes()[0].bytesused < need) {
      std::cerr << "warning: " << tag() << ": dropped frame " << d.seq << " (status " << int(md.status) << ", bytesused "
                << (md.planes().empty() ? 0u : md.planes()[0].bytesused) << ", need " << need << ")\n";
      requeue(d.req);
      return std::nullopt;
    }
    const Mapping& m = it->second;
    Image16 img;
    try {
      if (!m.addr || stride_ < size_t(width_) * 2 || m.length < need) throw HardwareError(tag() + ": invalid buffer mapping");
      dmabuf_sync(m.fd, DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ);
      img = rotate_cw(from_r16(m.addr, width_, height_, stride_), rotate_deg_);
      dmabuf_sync(m.fd, DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ);
    } catch (...) {
      requeue(d.req);
      throw;
    }
    requeue(d.req);
    Frame f;
    f.cam = index_;
    f.ts_ns = d.ts_ns;
    f.sequence = d.seq;
    f.img = std::move(img);
    return f;
}

void LibcameraCamera::convert_loop() {
  for (;;) {
    Done d{};
    long new_gaps = 0;
    uint64_t epoch = 0;
    {
      std::unique_lock<std::mutex> l(m_);
      cv_.wait(l, [&] { return !running_ || error_ || !q_.empty(); });
      if (!running_ || error_) return;
      new_gaps = gaps_ - gaps_reported_;
      gaps_reported_ = gaps_;
      d = q_.front();
      q_.pop_front();
      epoch = flush_epoch_;
    }
    if (new_gaps > 0)
      std::cerr << "warning: " << tag() << ": " << new_gaps << " frame(s) missing in the sequence (no buffer queued?)\n";
    try {
      if (std::optional<Frame> f = convert(d)) {
        std::lock_guard<std::mutex> l(m_);
        if (epoch != flush_epoch_) continue;   // flush() ran while this frame was converting: it predates the flush
        if (ready_.size() >= kReadyMax) ready_.pop_front();   // the consumer lags: keep the newest frames
        ready_.push_back(std::move(*f));
        cv_.notify_all();
      }
    } catch (const std::exception& e) {
      std::lock_guard<std::mutex> l(m_);
      worker_msg_ = e.what();
      error_ = true;
      cv_.notify_all();
      return;
    }
  }
}

std::optional<Frame> LibcameraCamera::wait_frame(std::chrono::milliseconds timeout) {
  if (!started_) throw HardwareError(tag() + ": not started");
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  std::unique_lock<std::mutex> l(m_);
  cv_.wait_until(l, deadline, [&] { return error_ || !ready_.empty(); });
  if (error_)
    throw HardwareError(worker_msg_.empty()
                            ? tag() + ": camera error (request cancelled while streaming: libcamera timeout?); rerun the command"
                            : worker_msg_);
  if (ready_.empty()) return std::nullopt;
  Frame f = std::move(ready_.front());
  ready_.pop_front();
  return f;
}

void LibcameraCamera::flush() {
  std::deque<Done> drop;
  {
    std::lock_guard<std::mutex> l(m_);
    drop.swap(q_);
    ready_.clear();
    ++flush_epoch_;
  }
  for (const Done& d : drop) requeue(d.req);
}
}  // namespace scanner
