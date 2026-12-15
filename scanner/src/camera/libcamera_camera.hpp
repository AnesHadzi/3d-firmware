#pragma once
// Only built with SCANNER_WITH_LIBCAMERA.
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <thread>
#include <vector>
#include "camera/camera.hpp"
namespace libcamera {
class Camera; class CameraManager; class CameraConfiguration; class FrameBuffer;
class FrameBufferAllocator; class Request; class Stream;
}
namespace scanner {
// One externally triggered IMX296 raw stream (R16, 1456x1088) via libcamera.
// The completion callback (libcamera thread) only queues; a worker thread per camera converts, requeues and hands the
// frames to wait_frame.
class LibcameraCamera : public Camera {
public:
  // Acquires the camera; throws HardwareError if it is in use.
  LibcameraCamera(std::shared_ptr<libcamera::CameraManager> cm, std::shared_ptr<libcamera::Camera> cam, int cam_index);
  ~LibcameraCamera() override;
  LibcameraCamera(const LibcameraCamera&) = delete;
  LibcameraCamera& operator=(const LibcameraCamera&) = delete;
  std::string id() const override;
  void start(const CameraSettings& s) override;
  void stop() override;
  std::optional<Frame> wait_frame(std::chrono::milliseconds timeout) override;
  void flush() override;
private:
  struct Done { libcamera::Request* req; int64_t ts_ns; uint32_t seq; };
  struct Mapping { const uint8_t* addr = nullptr; size_t length = 0; int fd = -1; };
  void on_complete(libcamera::Request* req);   // libcamera thread
  void requeue(libcamera::Request* req);
  std::optional<Frame> convert(const Done& d);   // worker thread
  void convert_loop();                           // worker thread: q_ -> ready_
  void unmap_all();
  std::string tag() const;

  std::shared_ptr<libcamera::CameraManager> cm_;
  std::shared_ptr<libcamera::Camera> cam_;
  int index_;
  std::unique_ptr<libcamera::CameraConfiguration> config_;
  std::unique_ptr<libcamera::FrameBufferAllocator> alloc_;
  libcamera::Stream* stream_ = nullptr;
  std::vector<std::unique_ptr<libcamera::Request>> requests_;
  std::map<const libcamera::FrameBuffer*, Mapping> planes_;   // plane 0 address per buffer
  std::vector<std::pair<void*, size_t>> mmaps_;                // one per distinct dmabuf fd
  int width_ = 0, height_ = 0; size_t stride_ = 0;
  int rotate_deg_ = 0;                      // from CameraSettings, applied to every frame
  bool started_ = false, streaming_ = false;
  int64_t last_seq_ = -1;                   // guarded by m_ (completion order)
  long gaps_ = 0, gaps_reported_ = 0;       // frames missing in the sequence (guarded by m_)

  std::mutex m_; std::condition_variable cv_;
  std::deque<Done> q_;                      // completed requests, not yet converted
  std::deque<Frame> ready_;                 // converted frames for wait_frame (at most kReadyMax)
  static constexpr size_t kReadyMax = 6;
  uint64_t flush_epoch_ = 0;                // bumped by flush(): a frame still converting then belongs to the past and is dropped
  std::thread worker_;
  std::string worker_msg_;                  // error text of the worker
  bool running_ = false, error_ = false;
};
}  // namespace scanner
