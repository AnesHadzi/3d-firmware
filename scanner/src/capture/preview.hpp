#pragma once
// Live camera preview (web UI: the Preview page, shown when web.bench is on). `scanner preview` runs PreviewLoop as a web job.
// The loop keeps the latest view of each camera in a directory on tmpfs; the web server only reads those files and
// writes control.json, so it still never touches the hardware itself.
//
// Files in the preview directory:
//   control.json  written by the server: {"exp_us": 2000, "gain": 1.0, "save": 0, "mark_clipped": false}. "save"
//                 is a counter: each increase saves the latest pair at full resolution.
//   alive         touched by the server whenever the page fetches a view; the loop exits when it is older than
//                 PreviewOptions::idle_exit (the page was closed).
//   cam0.jpg cam1.jpg  latest views: half size, sensor orientation like the snapshot PNGs (pixels at 1023 in red if asked).
//   stats.json    per camera: seq, mean, p99, clipped, sharpness; dt_us of the latest pair; the settings in use;
//                 the last saved files.
#include <chrono>
#include <filesystem>
#include <functional>
#include <optional>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "camera/camera.hpp"
#include "common/image.hpp"
#include "io/pulse_source.hpp"
namespace scanner {
struct ImageStats { double mean = 0; int p99 = 0; long clipped = 0; };
ImageStats image_stats(const Image16& img);   // clipped: pixels at 1023
// Variance of the Laplacian over the central third of the image (8-bit scale). Higher is sharper; compare values of
// the same scene only.
double sharpness(const Image16& img);
// 8-bit view: half size, sensor orientation (the cameras are mounted landscape). Gray (CV_8UC1); with
// mark_clipped BGR (CV_8UC3) with pixels at 1023 in red.
// zoom: the middle quarter of the sensor at full resolution (1 sensor pixel = 1 view pixel) instead of the whole
// image at half size: for focusing.
cv::Mat preview_view(const Image16& img, bool mark_clipped = false, bool zoom = false);

struct PreviewControl { double exp_us = 2000; double gain = 1.0; int save = 0; bool mark_clipped = false; bool zoom = false; };
constexpr double kPreviewMinExpUs = 50, kPreviewMaxExpUs = 50000, kPreviewMinGain = 1.0, kPreviewMaxGain = 16.0;
// Fields missing or of the wrong type keep `base`; numbers are clamped to the ranges above.
PreviewControl parse_preview_control(const std::string& json_text, const PreviewControl& base);
// Frame rate for an exposure: max_fps, lower if the pulse period would be under exposure + 2 ms.
double preview_fps(double exp_us, double max_fps);

struct PreviewOptions {
  std::filesystem::path dir;        // tmpfs, e.g. /dev/shm/scanner-preview
  std::filesystem::path save_dir;   // full-resolution saves, on the SD card
  double max_fps = 15;
  std::chrono::milliseconds frame_timeout{3000};   // a camera silent this long after (re)start: CaptureError
  std::chrono::milliseconds idle_exit{15000};      // `alive` older than this: return
};
// Runs until should_stop() (tests), the page goes idle, or an error. The cameras must be started (with `initial`'s
// gain); the loop starts and stops the pulses and restarts the cameras when the gain changes. Never touches the
// laser or LED. Throws CaptureError naming a camera that delivers no frames (trigger not wired?).
void run_preview(Camera& cam0, Camera& cam1, PulseSource& pulses, const PreviewOptions& o,
                 const PreviewControl& initial, const std::function<bool()>& should_stop = {});
}  // namespace scanner
