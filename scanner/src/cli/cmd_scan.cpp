#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <functional>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <utility>
#include <fstream>
#include <iostream>
#include <vector>
#include <opencv2/imgcodecs.hpp>
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "capture/preview.hpp"
#include "cli/hardware.hpp"
#include "common/errors.hpp"
#include "geometry/ply.hpp"
#include "laser/peaks.hpp"
#include "profile/profile.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
using clock = std::chrono::steady_clock;
constexpr double kStatsEverySec = 2.0;   // stats file and progress line while scanning

// What a scan writes into the output directory (RAM: nothing goes to the SD card). scan.ply is valid after every
// append, so a stopped or killed scan still opens; scan.json holds the stats.
class ScanOutput {
public:
  explicit ScanOutput(const fs::path& dir) : dir_(dir), ply_(dir / "scan.ply") {}
  void add(const ProfileResult& r) { ply_.append(r.points); merge_stats(stats_, r.stats); }
  void write_stats(double elapsed_ms) const { write_profile_stats(dir_ / "scan.json", 0, ply_.count(), stats_, elapsed_ms); }
  size_t points() const { return ply_.count(); }
private:
  fs::path dir_;
  PlyAppender ply_;
  ProfileStats stats_;
};

// One long-lived thread that finds the peaks of cam1 while the caller does cam0 (a thread per frame costs at 60 fps).
class PeakWorker {
public:
  PeakWorker(const PeakParams& cfg, LineAxis axis) : cfg_(cfg), axis_(axis), th_([this] { loop(); }) {}
  ~PeakWorker() {
    { std::lock_guard<std::mutex> l(m_); quit_ = true; }
    cv_.notify_all();
    th_.join();
  }
  void submit(const Image16& img) {
    { std::lock_guard<std::mutex> l(m_); img_ = &img; done_ = false; err_ = nullptr; }
    cv_.notify_all();
  }
  Peaks get() {   // waits for the submitted image
    std::unique_lock<std::mutex> l(m_);
    cv_.wait(l, [&] { return done_; });
    if (err_) std::rethrow_exception(err_);
    return std::move(out_);
  }
private:
  void loop() {
    for (;;) {
      const Image16* img = nullptr;
      {
        std::unique_lock<std::mutex> l(m_);
        cv_.wait(l, [&] { return quit_ || img_; });
        if (quit_) return;
        img = std::exchange(img_, nullptr);
      }
      Peaks p;
      std::exception_ptr err;
      try { p = find_peaks(*img, nullptr, cfg_, axis_); } catch (...) { err = std::current_exception(); }
      { std::lock_guard<std::mutex> l(m_); out_ = std::move(p); err_ = err; done_ = true; }
      cv_.notify_all();
    }
  }
  PeakParams cfg_; LineAxis axis_;
  std::mutex m_; std::condition_variable cv_;
  const Image16* img_ = nullptr; bool done_ = true, quit_ = false; Peaks out_; std::exception_ptr err_;
  std::thread th_;   // last: starts after the members above exist
};

// Colors for the cloud: one snapshot per camera taken before the sweep. A point takes the gray value of the pixel
// it was seen at (cam1 only for points seen by cam1 alone). Mono for now (r = g = b); an RGB camera replaces this
// class and fills the three channels.
class SnapshotColors {
public:
  explicit SnapshotColors(const StereoPair& p) : img_{&p.f0.img, &p.f1.img} {
    for (int c = 0; c < 2; ++c) {   // black = 1st percentile (sensor black level), white = 99.9th: stretch between them
      std::array<long, 1024> hist{};
      for (uint16_t v : img_[c]->data) ++hist[std::min<uint16_t>(v, 1023)];
      const double n = double(img_[c]->data.size());
      long acc = 0;
      int lo = 0, hi = 1023;
      for (int v = 0; v < 1024; ++v) {
        acc += hist[size_t(v)];
        if (acc < 0.01 * n) lo = v;
        if (acc >= 0.999 * n) { hi = v; break; }
      }
      black_[c] = lo;
      scale_[c] = 255.0 / std::max(hi - lo, 16);
    }
  }
  void apply(std::vector<ProfilePoint>& pts) const {
    for (ProfilePoint& pt : pts) {
      const int c = pt.source == 1 ? 1 : 0;
      const Image16& im = *img_[c];
      const int x = int(std::lround(pt.u)), y = int(std::lround(pt.v));
      if (x < 0 || y < 0 || x >= im.width || y >= im.height) continue;
      const uint8_t g = uint8_t(std::clamp((im.at(x, y) - black_[c]) * scale_[c], 0.0, 255.0));
      pt.color = {g, g, g};
    }
  }
  void write_png(const fs::path& file) const {   // cam0, as used for the colors
    cv::Mat m(img_[0]->height, img_[0]->width, CV_8UC1);
    for (int y = 0; y < m.rows; ++y)
      for (int x = 0; x < m.cols; ++x) m.at<uint8_t>(y, x) = uint8_t(std::clamp((img_[0]->at(x, y) - black_[0]) * scale_[0], 0.0, 255.0));
    cv::imwrite(file.string(), m);
  }
private:
  const Image16* img_[2];
  double black_[2] = {0, 0}, scale_[2] = {1, 1};
};
}  // namespace

namespace {
// `scan --bench`: trigger test, no processing and no pairing. Starts the pulses, prints what the kernel PWM channel
// holds, then reads every frame of both cameras for 6 s and reports the sensor timestamps per camera.
std::string read_attr_text(const fs::path& f) {
  std::ifstream in(f);
  std::string s;
  if (in) in >> s;
  return s.empty() ? "?" : s;
}
int run_scan_bench(const Config& cfg) {
  with_capture(cfg, cfg.capture, [&](CaptureController&, Hardware& hw) {
    const double period_ms = 1000.0 / cfg.capture.fps;
    hw.pulses->start(cfg.capture.fps, cfg.capture.exposure_us);
    struct Off { PulseSource& p; ~Off() { try { p.stop(); } catch (...) {} } } off{*hw.pulses};
    const fs::path d = hw.pwm_channel_dir;
    std::printf("bench: kernel pwm: period=%s ns duty_cycle=%s ns polarity=%s enable=%s | requested period %.0f ns, low %.0f ns\n",
                read_attr_text(d / "period").c_str(), read_attr_text(d / "duty_cycle").c_str(),
                read_attr_text(d / "polarity").c_str(), read_attr_text(d / "enable").c_str(), period_ms * 1e6,
                (cfg.capture.exposure_us - 14.26) * 1e3);
    Camera* cams[2] = {hw.cam0.get(), hw.cam1.get()};
    cams[0]->flush();
    cams[1]->flush();
    std::vector<int64_t> ts[2];
    const auto t_end = clock::now() + std::chrono::seconds(6);
    while (clock::now() < t_end) {
      for (int i = 0; i < 2; ++i)
        if (auto f = cams[i]->wait_frame(std::chrono::milliseconds(i == 0 ? 10 : 0))) ts[i].push_back(f->ts_ns);
    }
    for (int i = 0; i < 2; ++i) {
      std::vector<double> dt;
      int k1 = 0, k2 = 0, k3 = 0, other = 0;
      for (size_t n = 1; n < ts[i].size(); ++n) {
        const double ms = double(ts[i][n] - ts[i][n - 1]) / 1e6;
        dt.push_back(ms);
        const double k = ms / period_ms;
        if (std::abs(k - 1) < 0.1) ++k1; else if (std::abs(k - 2) < 0.1) ++k2; else if (std::abs(k - 3) < 0.1) ++k3; else ++other;
      }
      std::sort(dt.begin(), dt.end());
      const double span = ts[i].size() > 1 ? double(ts[i].back() - ts[i].front()) / 1e9 : 0;
      std::printf("bench: cam%d %zu frames, %.1f fps; frame gaps min %.2f median %.2f max %.2f ms; gaps of 1/2/3 periods: %d/%d/%d, other %d\n",
                  i, ts[i].size(), span > 0 ? double(ts[i].size() - 1) / span : 0.0, dt.empty() ? 0 : dt.front(),
                  dt.empty() ? 0 : dt[dt.size() / 2], dt.empty() ? 0 : dt.back(), k1, k2, k3, other);
    }
    int both = 0;   // frames of cam0 with a cam1 frame within 1 ms (the same pulse)
    for (int64_t t : ts[0]) {
      auto it = std::lower_bound(ts[1].begin(), ts[1].end(), t - 1000000);
      if (it != ts[1].end() && *it <= t + 1000000) ++both;
    }
    std::printf("bench: cam0 frames with a cam1 frame of the same pulse: %d of %zu\n", both, ts[0].size());
    std::fflush(stdout);
  });
  return kExitOk;
}
}  // namespace

int run_scan(const Config& cfg, const fs::path& out_dir, bool bench, size_t max_points) {
  if (bench) return run_scan_bench(cfg);
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: scan: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  if (!calib.laser_plane)
    std::cerr << "warning: no laser plane in " << cf.string() << ": two-camera points only (epipolar search)\n";
  fs::create_directories(out_dir);
  ScanOutput out(out_dir);
  const auto t0 = clock::now();
  auto elapsed_ms = [&] { return std::chrono::duration<double, std::milli>(clock::now() - t0).count(); };
  struct Finish {   // the stats file is written on every exit (error or "shutting down" after a Stop)
    ScanOutput& o; std::function<double()> ms;
    ~Finish() { try { o.write_stats(ms()); } catch (...) {} }
  } finish{out, elapsed_ms};
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) {
    // Gray colors for the points: one pair before the sweep (laser and LED stay off; the laser line is not
    // controllable here, so keep it off the scene while this runs).
    const StereoPair snap = ctl.snapshot(false, false);
    require_frame_size(calib, {snap.f0.img.width, snap.f0.img.height}, {snap.f1.img.width, snap.f1.img.height});
    const SnapshotColors colors(snap);
    colors.write_png(out_dir / "snapshot.png");
    PeakWorker cam1_worker(cfg.peaks, cfg.profile.line_axis);
    uint32_t frame = 0;
    double peaks_ms = 0, profile_ms = 0, write_ms = 0;   // processing time per stage; their sum above 1000/fps loses frames
    auto last_report = clock::now();
    const auto t_start = clock::now();
    std::printf("scan: started\n");
    std::fflush(stdout);
    ctl.stream([&](StereoPair&& p) {
      const auto t_a = clock::now();
      // The two cameras are independent: cam1 runs on another core.
      cam1_worker.submit(p.f1.img);
      const Peaks pk0 = find_peaks(p.f0.img, nullptr, cfg.peaks, cfg.profile.line_axis);
      const Peaks pk1 = cam1_worker.get();
      const auto t_b = clock::now();
      ProfileResult r = build_profile(calib.model, calib.laser_plane, pk0, pk1, cfg.profile);
      for (ProfilePoint& pt : r.points) pt.frame = frame;
      colors.apply(r.points);
      const auto t_c = clock::now();
      out.add(r);
      ++frame;
      const auto t_d = clock::now();
      auto ms = [](clock::time_point a, clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
      peaks_ms += ms(t_a, t_b); profile_ms += ms(t_b, t_c); write_ms += ms(t_c, t_d);
      if (std::chrono::duration<double>(clock::now() - last_report).count() >= kStatsEverySec) {
        last_report = clock::now();
        out.write_stats(elapsed_ms());
        const double wall = std::chrono::duration<double, std::milli>(clock::now() - t_start).count();
        std::printf("scan: %u frames (%.1f fps), %zu points; per frame: peaks %.1f ms, profile %.1f ms, write %.1f ms, wall %.1f ms\n",
                    frame, frame * 1000.0 / wall, out.points(), peaks_ms / frame, profile_ms / frame, write_ms / frame, wall / frame);
        std::fflush(stdout);
      }
      if (out.points() >= max_points) {   // RAM limit: end cleanly, the points so far are kept
        std::printf("scan: point limit %zu reached, stopping\n", max_points);
        std::fflush(stdout);
        return false;
      }
      return true;   // runs until Stop (SIGTERM -> all_off -> stream throws "shutting down"), the limit or an error
    });
  });
  return kExitOk;
}
}  // namespace scanner
