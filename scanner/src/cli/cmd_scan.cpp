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
#include "profile/laser_roi.hpp"
#include "profile/profile.hpp"
#include "turntable/track_config.hpp"
#include "turntable/tracker.hpp"
#include <memory>
#include <optional>
namespace fs = std::filesystem;
namespace scanner {
namespace {
using clock = std::chrono::steady_clock;
constexpr double kStatsEverySec = 2.0;   // stats file and progress line while scanning

// Line test (a flat target, nothing moving): per image row the mean and spread of the laser peak over the frames. The
// spread is the noise of one peak in pixels, with no motion, slope or hole in it.
class RowNoise {
public:
  void add(const Peaks& p) {
    if (n_.empty()) { n_.assign(p.size(), 0); mean_.assign(p.size(), 0); m2_.assign(p.size(), 0); fw_.assign(p.size(), 0); seen_.assign(p.size(), 0); }
    for (size_t i = 0; i < p.size(); ++i) {
      if (p.reason[i] != Reason::NoLaser) ++seen_[i];
      if (p.reason[i] != Reason::Ok) continue;
      const double x = p.pos[i], d = x - mean_[i];
      ++n_[i];
      mean_[i] += d / n_[i]; m2_[i] += d * (x - mean_[i]); fw_[i] += p.fwhm[i];
    }
    ++frames_;
  }
  // Summary over the rows that had a laser peak in at least half of the frames.
  void write(const fs::path& file, const char* name, std::ofstream& f) const {
    std::vector<double> sd, fw, okshare;
    for (size_t i = 0; i < n_.size(); ++i) {
      if (seen_[i] * 2 < frames_ || frames_ < 3) continue;
      okshare.push_back(double(n_[i]) / frames_);
      if (n_[i] >= 3) { sd.push_back(std::sqrt(m2_[i] / (n_[i] - 1))); fw.push_back(fw_[i] / n_[i]); }
    }
    auto pct = [](std::vector<double> v, double q) { if (v.empty()) return 0.0; std::sort(v.begin(), v.end()); return v[size_t(q * double(v.size() - 1))]; };
    f << "  \"" << name << "\": {\"rows_with_laser\": " << okshare.size() << ", \"ok_share_median\": " << pct(okshare, 0.5)
      << ", \"peak_sd_px_p10\": " << pct(sd, 0.1) << ", \"peak_sd_px_median\": " << pct(sd, 0.5) << ", \"peak_sd_px_p90\": " << pct(sd, 0.9)
      << ", \"fwhm_px_median\": " << pct(fw, 0.5) << ", \"row_mean_px\": [";
    for (size_t i = 0; i < n_.size(); ++i) f << (i ? "," : "") << (n_[i] ? mean_[i] : -1.0);
    f << "]}";
    (void)file;
  }
  int frames() const { return frames_; }
private:
  std::vector<int> n_, seen_;
  std::vector<double> mean_, m2_, fw_;
  int frames_ = 0;
};

// What a scan writes into the output directory (RAM: nothing goes to the SD card). scan.ply is valid after every
// append, so a stopped or killed scan still opens; scan.json holds the stats.
class ScanOutput {
public:
  explicit ScanOutput(const fs::path& dir) : dir_(dir), ply_(dir / "scan.ply") {}
  // Every point is appended once and never changed: the stream sends each point once, and the PC averages.
  void add(const ProfileResult& r) {
    ply_.append(r.points);
    merge_stats(stats_, r.stats);
  }
  void write_stats(double elapsed_ms) const { write_profile_stats(dir_ / "scan.json", 0, ply_.count(), stats_, elapsed_ms); }
  size_t points() const { return ply_.count(); }
private:
  fs::path dir_;
  PlyAppender ply_;
  ProfileStats stats_;
};

// One long-lived thread that does the per-camera work of cam1 (laser peaks, turntable dots) while the caller does cam0
// (a thread per frame costs at 60 fps).
class CamWorker {
public:
  CamWorker() : th_([this] { loop(); }) {}
  ~CamWorker() {
    { std::lock_guard<std::mutex> l(m_); quit_ = true; }
    cv_.notify_all();
    th_.join();
  }
  void submit(std::function<void()> job) {   // the job must stay valid until wait() returns
    { std::lock_guard<std::mutex> l(m_); job_ = std::move(job); done_ = false; err_ = nullptr; }
    cv_.notify_all();
  }
  void wait() {   // for the submitted job; rethrows what it threw
    std::unique_lock<std::mutex> l(m_);
    cv_.wait(l, [&] { return done_; });
    if (err_) std::rethrow_exception(err_);
  }
private:
  void loop() {
    for (;;) {
      std::function<void()> job;
      {
        std::unique_lock<std::mutex> l(m_);
        cv_.wait(l, [&] { return quit_ || job_; });
        if (quit_) return;
        job = std::exchange(job_, nullptr);
      }
      std::exception_ptr err;
      try { job(); } catch (...) { err = std::current_exception(); }
      { std::lock_guard<std::mutex> l(m_); err_ = err; done_ = true; }
      cv_.notify_all();
    }
  }
  std::mutex m_; std::condition_variable cv_;
  std::function<void()> job_; bool done_ = true, quit_ = false; std::exception_ptr err_;
  std::thread th_;   // last: starts after the members above exist
};

// Per-frame turntable pose, one CSV line per frame, plus a small summary file for the web UI and the PC.
class PoseLog {
public:
  explicit PoseLog(const fs::path& dir) : dir_(dir), csv_(dir / "poses.csv") {
    csv_ << "frame,t_ms,valid,acquired,turn_deg,theta_deg,tilt_deg,tilt_x_deg,tilt_y_deg,shift_x_mm,shift_y_mm,shift_z_mm,rms_px,dots_cam0,dots_cam1,sigma_deg,step_deg\n";
  }
  void add(uint32_t frame, double t_ms, const PoseEstimate& e) {
    char b[320];
    std::snprintf(b, sizeof b, "%u,%.1f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,%.3f,%d,%d,%.4f,%.3f\n", frame, t_ms, int(e.valid),
                  int(e.acquired), e.turn_deg, e.axis.theta_deg, e.axis.tilt_deg, e.axis.tilt_x_deg, e.axis.tilt_y_deg, e.axis.shift_mm[0],
                  e.axis.shift_mm[1], e.axis.shift_mm[2], e.rms_px, e.n_used[0], e.n_used[1], e.sigma_deg, e.step_deg);
    csv_ << b;
    csv_.flush();   // a Stop ends the process at once (signals.cpp), so nothing may wait in a buffer
    if (e.valid) {
      ++posed_; last_ = e; max_step_ = std::max(max_step_, std::abs(e.step_deg));
      if (std::abs(e.step_deg) > 2.5) ++fast_;
      if (e.acquired) ++acquired_;
    } else ++no_pose_;
  }
  void flush() { csv_.flush(); }
  void write_summary() {
    flush();
    char b[512];
    std::snprintf(b, sizeof b,
                  "{\"frames_posed\": %d, \"frames_no_pose\": %d, \"acquisitions\": %d, \"frames_too_fast\": %d, \"max_step_deg\": %.3f, "
                  "\"turn_deg\": %.3f, \"tilt_deg\": %.4f, \"dots\": %d}\n",
                  posed_, no_pose_, acquired_, fast_, max_step_, last_.turn_deg, last_.axis.tilt_deg, last_.n_used[0] + last_.n_used[1]);
    std::ofstream(dir_ / "turntable.json", std::ios::trunc) << b;
  }
  int posed() const { return posed_; } int no_pose() const { return no_pose_; }
  const PoseEstimate& last() const { return last_; }
  int fast() const { return fast_; }
  double max_step() const { return max_step_; }
  int acquisitions() const { return acquired_; }
private:
  fs::path dir_; std::ofstream csv_;
  int posed_ = 0, no_pose_ = 0, acquired_ = 0, fast_ = 0; double max_step_ = 0; PoseEstimate last_;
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

TrackParams smooth_params(const TurntableConfig& c) {   // tilt and shift smoothing is for scans: the calibration measures them
  TrackParams p = track_params_from(c);
  p.smooth_s = c.wobble_smooth_s;
  return p;
}

int run_scan(const Config& cfg, const fs::path& out_dir, bool bench, size_t max_points, double line_test_s) {
  if (bench) return run_scan_bench(cfg);
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: scan: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  if (!calib.laser_plane)
    std::cerr << "warning: no laser plane in " << cf.string() << ": two-camera points only (epipolar search)\n";
  std::unique_ptr<TurntableTracker> tt;
  if (cfg.turntable.enabled && line_test_s <= 0) {   // a line test keeps the rig frame: nothing moves, no pose
    if (calib.turntable) {
      tt = std::make_unique<TurntableTracker>(calib.model, calib.turntable->table, calib.turntable->rig_from_axis.inverse(),
                                              smooth_params(cfg.turntable));
      tt->set_field(calib.turntable->field[0], calib.turntable->field[1]);
    } else
      std::cerr << "warning: no turntable calibration in " << cf.string() << " (run turntable-calib): points stay in the rig frame\n";
  }
  fs::create_directories(out_dir);
  ScanOutput out(out_dir);
  RowNoise noise0, noise1;   // line test: how much each row's peak moves from frame to frame
  std::unique_ptr<PoseLog> poses;
  if (tt) poses = std::make_unique<PoseLog>(out_dir);
  const auto t0 = clock::now();
  auto elapsed_ms = [&] { return std::chrono::duration<double, std::milli>(clock::now() - t0).count(); };
  struct Finish {   // the stats file is written on every exit (error or "shutting down" after a Stop)
    ScanOutput& o; std::function<double()> ms; PoseLog* pl;
    RowNoise* n0; RowNoise* n1; fs::path dir;
    ~Finish() {
      try { o.write_stats(ms()); if (pl) pl->write_summary(); } catch (...) {}
      try {
        if (n0->frames() > 0) {
          std::ofstream f(dir / "line_test.json", std::ios::trunc);
          f << "{\n  \"frames\": " << n0->frames() << ",\n";
          n0->write(dir, "cam0", f); f << ",\n";
          n1->write(dir, "cam1", f); f << "\n}\n";
        }
      } catch (...) {}
    }
  } finish{out, elapsed_ms, poses.get(), &noise0, &noise1, out_dir};
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) {
    // Gray colors for the points: one pair before the sweep, laser and LED off. The laser is switched on after it
    // and stays on until the scan ends.
    const StereoPair snap = ctl.snapshot(false, false);
    require_frame_size(calib, {snap.f0.img.width, snap.f0.img.height}, {snap.f1.img.width, snap.f1.img.height});
    const SnapshotColors colors(snap);
    colors.write_png(out_dir / "snapshot.png");
    // The laser is a fixed plane: in each row it can only be where that plane meets the working depth.
    PeakParams scan_peaks = cfg.peaks;   // a lopsided or split line still gives a point, with less weight (profile.doubtful_weight)
    scan_peaks.keep_doubtful = cfg.profile.doubtful_weight > 0;
    Rigid kept_pose; bool have_kept = false; uint32_t still_frames = 0;   // the disc at the last frame that added points
    std::optional<LaserRoi> roi0, roi1;
    const std::optional<Plane> plane = cfg.profile.swept_laser ? std::nullopt : calib.laser_plane;   // a swept laser has no known plane
    auto line_len = [&](const CameraModel& c) { return cfg.profile.line_axis == LineAxis::Rows ? c.size.width : c.size.height; };
    if (cfg.profile.swept_laser && tt && cfg.peaks.roi_margin_px > 0) {   // the laser can be anywhere in the turntable volume
      const TurntableConfig& tc = cfg.turntable;
      const double e = std::max(tc.roi_extra_mm, 0.0), r = tc.crop_radius_mm + e, z0 = tc.crop_z_min_mm - e, z1 = tc.crop_z_max_mm + e;
      std::vector<cv::Vec3d> outline;
      for (int k = 0; k < 72; ++k) {
        const double a = 2 * CV_PI * k / 72;
        for (double z : {z0, z1}) outline.push_back(calib.turntable->rig_from_axis * cv::Vec3d(r * std::cos(a), r * std::sin(a), z));
      }
      roi0 = make_volume_roi(calib.model, 0, cfg.profile.line_axis, outline, cfg.peaks.roi_margin_px);
      roi1 = make_volume_roi(calib.model, 1, cfg.profile.line_axis, outline, cfg.peaks.roi_margin_px);
      std::printf("scan: SWEPT LASER: no laser plane used, two-camera points only; laser search in the whole turntable volume (r %.0f mm, z %.0f..%.0f mm) + %.0f px: %.0f%% / %.0f%% of the image (cam0 / cam1)\n",
                  r, z0, z1, cfg.peaks.roi_margin_px, 100 * roi_area_share(*roi0, line_len(calib.model.cam0)), 100 * roi_area_share(*roi1, line_len(calib.model.cam1)));
    } else if (cfg.profile.swept_laser) {
      std::printf("scan: SWEPT LASER: no laser plane used, two-camera points only; the whole image is searched (no turntable calibration)\n");
    } else if (calib.laser_plane && cfg.peaks.roi_margin_px > 0) {
      const PeakParams& pp = cfg.peaks;
      if (tt && cfg.turntable.roi_extra_mm >= 0) {   // the volume over the disc (calibrated axis frame), a little larger than the crop
        const Rigid axis_from_rig = calib.turntable->rig_from_axis.inverse();
        const TurntableConfig& tc = cfg.turntable;
        const double e = tc.roi_extra_mm, r = tc.crop_radius_mm + e, z0 = tc.crop_z_min_mm - e, z1 = tc.crop_z_max_mm + e;
        auto inside = [&](const cv::Vec3d& X) {
          const cv::Vec3d a = axis_from_rig * X;
          return a[0] * a[0] + a[1] * a[1] <= r * r && a[2] >= z0 && a[2] <= z1;
        };
        roi0 = make_laser_roi(calib.model, *calib.laser_plane, 0, cfg.profile.line_axis, inside, pp.roi_margin_px);
        roi1 = make_laser_roi(calib.model, *calib.laser_plane, 1, cfg.profile.line_axis, inside, pp.roi_margin_px);
        std::printf("scan: laser search limited to the turntable volume (r %.0f mm, z %.0f..%.0f mm) + %.0f px: %.0f%% / %.0f%% of the image (cam0 / cam1)\n",
                    r, z0, z1, pp.roi_margin_px, 100 * roi_area_share(*roi0, line_len(calib.model.cam0)), 100 * roi_area_share(*roi1, line_len(calib.model.cam1)));
      } else {
        roi0 = make_laser_roi(calib.model, *calib.laser_plane, 0, cfg.profile.line_axis, pp.roi_z_min_mm, pp.roi_z_max_mm, pp.roi_margin_px);
        roi1 = make_laser_roi(calib.model, *calib.laser_plane, 1, cfg.profile.line_axis, pp.roi_z_min_mm, pp.roi_z_max_mm, pp.roi_margin_px);
        std::printf("scan: laser search limited to depth %.0f..%.0f mm + %.0f px: %.0f%% / %.0f%% of the image (cam0 / cam1)\n",
                    pp.roi_z_min_mm, pp.roi_z_max_mm, pp.roi_margin_px, 100 * roi_area_share(*roi0, line_len(calib.model.cam0)), 100 * roi_area_share(*roi1, line_len(calib.model.cam1)));
      }
    }
    CamWorker cam1_worker;
    uint32_t frame = 0;
    double peaks_ms = 0, profile_ms = 0, write_ms = 0, find0_ms = 0, find1_ms = 0, obs0_ms = 0, obs1_ms = 0, upd_ms = 0, acq_ms = 0;   // processing time per stage; their sum above 1000/fps loses frames
    auto last_report = clock::now();
    const auto t_start = clock::now();
    std::printf("scan: started\n");
    std::fflush(stdout);
    ctl.stream([&](StereoPair&& p) {
      const auto t_a = clock::now();
      // The two cameras are independent: cam1 runs on another core.
      Peaks pk0, pk1;
      CamObs dots0, dots1;
      const bool acquiring = tt && !tt->locked();
      const Rigid predicted = tt ? tt->predict(p.f0.ts_ns) : Rigid{};
      cam1_worker.submit([&] {
        const auto a = clock::now();
        pk1 = find_peaks(p.f1.img, nullptr, scan_peaks, cfg.profile.line_axis, roi1 ? &*roi1 : nullptr);
        const auto b = clock::now();
        if (tt) dots1 = tt->observe(1, p.f1.img, predicted, acquiring);
        find1_ms += std::chrono::duration<double, std::milli>(b - a).count();
        obs1_ms += std::chrono::duration<double, std::milli>(clock::now() - b).count();
      });
      const auto a0 = clock::now();
      pk0 = find_peaks(p.f0.img, nullptr, scan_peaks, cfg.profile.line_axis, roi0 ? &*roi0 : nullptr);
      const auto b0 = clock::now();
      if (tt) dots0 = tt->observe(0, p.f0.img, predicted, acquiring);
      const auto c0 = clock::now();
      cam1_worker.wait();
      if (line_test_s > 0) { noise0.add(pk0); noise1.add(pk1); }
      const auto u0 = clock::now();
      PoseEstimate pose;
      if (tt) pose = tt->update(p.f0.ts_ns, predicted, acquiring, dots0, dots1);
      {
        const double u = std::chrono::duration<double, std::milli>(clock::now() - u0).count();
        upd_ms += u; if (acquiring) acq_ms += u;
        find0_ms += std::chrono::duration<double, std::milli>(b0 - a0).count();
        obs0_ms += std::chrono::duration<double, std::milli>(c0 - b0).count();
      }
      const auto t_b = clock::now();
      ProfileResult r = build_profile(calib.model, plane, pk0, pk1, cfg.profile);
      for (ProfilePoint& pt : r.points) pt.frame = frame;
      colors.apply(r.points);
      if (tt) {   // into the turntable's frame; a frame without a pose has no place in the cloud
        poses->add(frame, std::chrono::duration<double, std::milli>(clock::now() - t_start).count(), pose);
        const TurntableConfig& tc = cfg.turntable;
        // A disc that has not moved since the last frame with points would only repeat them.
        bool still = false;
        if (pose.valid && tc.min_step_deg > 0 && !cfg.profile.swept_laser) {   // a swept laser is moved over a disc that stands still: every frame counts
          if (have_kept) {
            const Rigid d = kept_pose.inverse() * pose.pose;
            const cv::Vec3d w = rot_log(d.R);
            still = std::sqrt(w.dot(w)) * 180.0 / CV_PI < tc.min_step_deg && std::sqrt(d.t.dot(d.t)) < 0.1;   // turn under the limit and shift under 0.1 mm
          }
          if (!still) { kept_pose = pose.pose; have_kept = true; }
          else ++still_frames;
        }
        if (still) {
          r.points.clear();
        } else if (pose.valid) {
          const Rigid inv = pose.pose.inverse();
          for (ProfilePoint& pt : r.points) {
            const cv::Vec3d X = inv * cv::Vec3d(pt.X[0], pt.X[1], pt.X[2]);
            pt.X = cv::Vec3f(float(X[0]), float(X[1]), float(X[2]));
          }
          r.points.erase(std::remove_if(r.points.begin(), r.points.end(), [&](const ProfilePoint& pt) {
            return !(std::hypot(pt.X[0], pt.X[1]) <= tc.crop_radius_mm && pt.X[2] >= tc.crop_z_min_mm && pt.X[2] <= tc.crop_z_max_mm);
          }), r.points.end());
        } else {
          r.points.clear();
        }
      }
      const auto t_c = clock::now();
      out.add(r);
      ++frame;
      const auto t_d = clock::now();
      auto ms = [](clock::time_point a, clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
      peaks_ms += ms(t_a, t_b); profile_ms += ms(t_b, t_c); write_ms += ms(t_c, t_d);
      if (std::chrono::duration<double>(clock::now() - last_report).count() >= kStatsEverySec) {
        last_report = clock::now();
        out.write_stats(elapsed_ms());
        if (poses) poses->write_summary();
        const double wall = std::chrono::duration<double, std::milli>(clock::now() - t_start).count();
        std::printf("scan: %u frames (%.1f fps), %zu points; per frame: peaks %.1f ms, profile %.1f ms, write %.1f ms, wall %.1f ms\n",
                    frame, frame * 1000.0 / wall, out.points(), peaks_ms / frame, profile_ms / frame, write_ms / frame, wall / frame);
        std::printf("scan: per frame cam0 find_peaks %.1f dots %.1f ms; cam1 find_peaks %.1f dots %.1f ms; pose update %.1f ms (searching %.1f)\n",
                    find0_ms / frame, obs0_ms / frame, find1_ms / frame, obs1_ms / frame, upd_ms / frame, acq_ms / frame);
        if (poses) {
          const PoseEstimate& e = poses->last();
          if (poses->posed() == 0) {
            const auto a = tt->acquire_info();
            std::printf("scan: turntable dots not found in %d frames, no points kept (blobs %d/%d, stereo pairs %d, ring %d, dots matched %d): light the disc and keep it in view of both cameras\n",
                        poses->no_pose(), a.blobs0, a.blobs1, a.paired, a.ring, a.matched);
          }
          else
            std::printf("scan: turntable turn %.1f deg, tilt %.3f deg, dots %d+%d, rms %.2f px; frames without pose %d, turned too fast %d, disc still (no points) %u\n",
                        e.turn_deg, e.axis.tilt_deg, e.n_used[0], e.n_used[1], e.rms_px, poses->no_pose(), poses->fast(), still_frames);
          if (poses->fast() > 0 || poses->no_pose() > 5)
            std::printf("scan: WARNING the disc turns too fast for the dots (largest step %.1f deg a frame, 2.5 is the limit = %.0f deg/s at %.0f fps), %d re-acquisitions: turn it slower, the cloud is wrong where the lock was lost\n",
                        poses->max_step(), 2.5 * frame * 1000.0 / wall, frame * 1000.0 / wall, poses->acquisitions());
        }
        std::fflush(stdout);
      }
      if (line_test_s > 0 && std::chrono::duration<double>(clock::now() - t_start).count() >= line_test_s) {
        std::printf("scan: line test done, %u frames\n", frame);
        std::fflush(stdout);
        return false;
      }
      if (out.points() >= max_points) {   // RAM limit: end cleanly, the points so far are kept
        std::printf("scan: point limit %zu reached, stopping\n", max_points);
        std::fflush(stdout);
        return false;
      }
      return true;   // runs until Stop (SIGTERM -> all_off -> stream throws "shutting down"), the limit or an error
    }, /*laser=*/true);
  });
  return kExitOk;
}
}  // namespace scanner
