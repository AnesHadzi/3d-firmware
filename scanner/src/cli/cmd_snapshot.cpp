#include <array>
#include <cstdio>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "common/errors.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
struct ImgStats { double mean = 0; int p99 = 0; long clipped = 0; };
ImgStats image_stats(const Image16& img) {
  std::array<long, 1024> hist{};
  double sum = 0;
  for (uint16_t v : img.data) { ++hist[std::min<uint16_t>(v, 1023)]; sum += v; }
  ImgStats s;
  const size_t n = img.data.size();
  if (n == 0) return s;
  s.mean = sum / double(n);
  s.clipped = hist[1023];
  const double target = 0.99 * double(n);
  long acc = 0;
  for (int v = 0; v < 1024; ++v) {
    acc += hist[size_t(v)];
    if (double(acc) >= target) { s.p99 = v; break; }
  }
  return s;
}
// 8-bit (value >> 2), rotated 90 deg clockwise for viewing (sensor is mounted portrait).
void write_view_png(const fs::path& file, const Image16& img) {
  cv::Mat m8(img.height, img.width, CV_8UC1);
  for (int y = 0; y < img.height; ++y)
    for (int x = 0; x < img.width; ++x) m8.at<uint8_t>(y, x) = uint8_t(std::min<int>(img.at(x, y), 1023) >> 2);
  cv::Mat rot;
  cv::rotate(m8, rot, cv::ROTATE_90_CLOCKWISE);
  if (!cv::imwrite(file.string(), rot)) throw CaptureError("cannot write " + file.string());
}
}  // namespace

int run_snapshot(const Config& cfg, const SnapshotOptions& o) {
  CaptureConfig cap = cfg.capture;
  if (o.exp_us) cap.exposure_us = *o.exp_us;
  if (o.gain) cap.gain = *o.gain;
  std::error_code ec;
  fs::create_directories(o.out, ec);
  if (ec) throw CaptureError("cannot create " + o.out.string() + ": " + ec.message());
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) {
    const StereoPair p = ctl.snapshot(o.laser, o.led);
    ctl.all_off();
    const Frame* f[2] = {&p.f0, &p.f1};
    std::printf("exposure_us=%.1f gain=%.2f laser=%d led=%d\n", cap.exposure_us, cap.gain, int(o.laser), int(o.led));
    for (int c = 0; c < 2; ++c) {
      const fs::path file = o.out / ("snapshot_cam" + std::to_string(c) + ".png");
      write_view_png(file, f[c]->img);
      const ImgStats s = image_stats(f[c]->img);
      std::printf("cam%d mean=%.2f p99=%d clipped=%ld seq=%u -> %s\n", c, s.mean, s.p99, s.clipped, f[c]->sequence,
                  file.string().c_str());
    }
    std::printf("dt_us=%.1f\n", double(p.dt_ns()) / 1000.0);
  });
  return kExitOk;
}
}  // namespace scanner
