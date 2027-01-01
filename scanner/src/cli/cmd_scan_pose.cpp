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
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "capture/preview.hpp"
#include "cli/hardware.hpp"
#include "cli/pose_scan.hpp"
#include "cli/servo.hpp"
#include "io/servo.hpp"
#include "common/errors.hpp"
#include "common/util.hpp"
#include "geometry/ply.hpp"
#include "laser/exposure.hpp"
#include "laser/peaks.hpp"
#include "profile/disc_lines.hpp"
#include "profile/laser_axis.hpp"
#include "profile/laser_roi.hpp"
#include "profile/profile.hpp"
#include "storage/line_strips.hpp"
#include "storage/session.hpp"
#include "turntable/crop.hpp"
#include "turntable/camera_drift.hpp"
#include "turntable/pose_measure.hpp"
#include "turntable/rigid.hpp"
#include <memory>
#include <optional>
namespace fs = std::filesystem;
namespace scanner {
namespace {
using clock = std::chrono::steady_clock;
constexpr double kLaserSettle = 1.0;   // s: after the laser goes on, frames are dropped this long (they showed lines in the air)
constexpr double kStatsEverySec = 2.0;   // stats file and progress line while scanning
// Test record for the noise work: a few raw laser pictures of every sweep, one in kLaserPictureEvery frames. They are
// held in memory and written after the sweep, so that writing them loses no frames.
constexpr uint32_t kLaserPictureEvery = 500, kLaserPictureFirst = 250;
// The probe that limits the sweep: a frame shows the object if it has this many points higher than this over the disc.
constexpr float kObjectMinZmm = 2.0f;
constexpr size_t kObjectMinPoints = 20;
constexpr int kLineSupport = 2;             // PeakParams::line_support
constexpr double kProbeLimit = 60;        // counts: the probe's long exposure shows faint glow too, which must not widen the sweep
constexpr double kSweepMarginDeg = 2.0;   // added on each side of where the object was seen (the servo lags a little)
constexpr double kServoTravelS = 0.3;     // the servo catches up with its angle
constexpr double kDarkProbe = 3000;       // us x gain of the probe's dark half: the line on a white object stays below the clipping level
constexpr double kLongestLaserUs = 11500; // capture.auto_exposure: the laser moves on during a longer one
constexpr double kOverexposedShare = 0.05;

// The laser-off picture of a station and what must stand above it to be the laser.
struct Room {
  StereoPair off;
  Image16 lim0, lim1;
  Room(StereoPair p, double gain, double least) : off(std::move(p)), lim0(light_limits(off.f0.img, gain, least)), lim1(light_limits(off.f1.img, gain, least)) {}
};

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
  void write(const char* name, std::ofstream& f) const {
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
  ScanOutput(const fs::path& dir, bool append) : dir_(dir), ply_(dir / "scan.ply", append) {}
  // Every point is appended once and never changed: the stream sends each point once, and the PC averages.
  void add(const ProfileResult& r) {
    ply_.append(r.points);
    merge_stats(stats_, r.stats);
  }
  void write_stats(double elapsed_ms) const { write_profile_stats(dir_ / "scan.json", ply_.count(), stats_, elapsed_ms, light.exposure_us, light.gain); }
  LaserExposure light{0, 0};   // of the laser pictures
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

// One CSV line per frame with the pose the frame was placed with (the fixed pose of the scan, repeated): the PC reads it
// to know where the cameras were for each point. The next station of a scan continues the file: frame numbers and times go on.
class PoseLog {
public:
  PoseLog(const fs::path& dir, bool append) {
    const fs::path f = dir / "poses.csv";
    if (append && fs::is_regular_file(f)) {
      std::ifstream in(f);
      std::string line, last;
      std::getline(in, line);   // header
      while (std::getline(in, line)) if (!line.empty()) { last = line; ++next_frame_; }
      if (!last.empty()) {   // frame,t_ms,...
        const size_t c1 = last.find(','), c2 = last.find(',', c1 + 1);
        if (c1 != std::string::npos && c2 != std::string::npos) t_offset_ms_ = std::atof(last.substr(c1 + 1, c2 - c1 - 1).c_str());
      }
      csv_.open(f, std::ios::app);
    } else {
      csv_.open(f, std::ios::trunc);
      csv_ << "frame,t_ms,valid,acquired,turn_deg,theta_deg,tilt_deg,tilt_x_deg,tilt_y_deg,shift_x_mm,shift_y_mm,shift_z_mm,rms_px,dots_cam0,dots_cam1,sigma_deg,step_deg\n";
    }
    if (!csv_) throw std::runtime_error("cannot write " + f.string());
  }
  uint32_t next_frame() const { return next_frame_; }
  double t_offset_ms() const { return t_offset_ms_; }
  void add(uint32_t frame, double t_ms, const AxisPose& a) {
    char b[320];
    std::snprintf(b, sizeof b, "%u,%.1f,1,0,%.4f,%.4f,%.4f,%.4f,%.4f,%.3f,%.3f,%.3f,0.000,0,0,0.0000,0.000\n", frame, t_ms, a.theta_deg, a.theta_deg,
                  a.tilt_deg, a.tilt_x_deg, a.tilt_y_deg, a.shift_mm[0], a.shift_mm[1], a.shift_mm[2]);
    csv_ << b;
    csv_.flush();   // a Stop ends the process at once (signals.cpp), so nothing may wait in a buffer
  }
private:
  std::ofstream csv_;
  uint32_t next_frame_ = 0; double t_offset_ms_ = 0;
};

// `scan --bench`: trigger test, no processing and no pairing. Starts the pulses, prints what the kernel PWM channel
// holds, then reads every frame of both cameras for 6 s and reports the sensor timestamps per camera.
int run_scan_pose_bench(const Config& cfg) {
  with_capture(cfg, cfg.capture, [&](CaptureController&, Hardware& hw) {
    const double fps = effective_fps(cfg.capture.fps, cfg.capture.exposure_us);
    const double period_ms = 1000.0 / fps;
    hw.pulses->start(fps, cfg.capture.exposure_us);
    struct Off { PulseSource& p; ~Off() { try { p.stop(); } catch (...) {} } } off{*hw.pulses};
    const fs::path d = hw.pwm_channel_dir;
    std::printf("bench: kernel pwm: period=%s ns duty_cycle=%s ns polarity=%s enable=%s | requested period %.0f ns, low %.0f ns\n",
                read_word(d / "period").c_str(), read_word(d / "duty_cycle").c_str(),
                read_word(d / "polarity").c_str(), read_word(d / "enable").c_str(), period_ms * 1e6,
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

int scan_pose(const Config& cfg, const CalibFile& calib, CaptureController& ctl, Servo* servo, const ScanArgs& a) {
  const fs::path& out_dir = a.out_dir;
  const fs::path& pose_file = a.pose_file;
  const bool append = a.append;
  const double line_test_s = a.line_test_s;
  const size_t max_points = a.max_points;
  auto note = [&](const char* text) {
    std::printf("scan: NOTE %s\n", text);
    if (a.notes && std::find(a.notes->begin(), a.notes->end(), text) == a.notes->end()) a.notes->push_back(text);
  };
  const fs::path cf = calib_file(cfg);   // for the messages
  const bool disc = cfg.turntable.enabled && calib.turntable && line_test_s <= 0;   // the laser search is limited to the disc
  std::optional<Rigid> fixed;
  AxisPose fixed_axis;
  StereoModel model = calib.model;   // with a pose: the cameras as the dots saw them just now
  if (line_test_s <= 0 && !pose_file.empty()) {
    if (!calib.turntable) {
      std::cerr << "scanner: scan: no turntable calibration in " << cf.string() << " (run turntable-calib)\n";
      return kExitNoCalib;
    }
    fixed = read_pose_file(pose_file);
    if (!fixed) {
      std::cerr << "scanner: scan: no valid pose in " << pose_file.string() << ": run pose first\n";
      return kExitFail;
    }
    model = turn_cam1(calib.model, read_cam1_turn(pose_file));
    fixed_axis = axis_pose(calib.turntable->rig_from_axis.inverse(), *fixed);
    std::printf("scan: fixed pose: turn %.3f deg, tilt %.3f deg, shift %.3f %.3f %.3f mm\n", fixed_axis.theta_deg, fixed_axis.tilt_deg,
                fixed_axis.shift_mm[0], fixed_axis.shift_mm[1], fixed_axis.shift_mm[2]);
  } else if (line_test_s <= 0)
    std::cerr << "warning: no pose given (scan-pose --pose <file>, from `scanner pose --out`): points stay in the rig frame\n";
  fs::create_directories(out_dir);
  if (!append) {
    std::error_code ec;
    fs::remove(out_dir / kScanTimeFile, ec);   // the last scan's
    try { start_line_strips(out_dir, cfg.capture.save_lines && line_test_s <= 0 ? cfg.capture.lines_dir : ""); }
    catch (const std::exception& e) { std::printf("scan: NOTE the folder for the laser lines: %s\n", e.what()); }
  }
  ScanOutput out(out_dir, append);
  RowNoise noise0, noise1;   // line test: how much each row's peak moves from frame to frame
  std::unique_ptr<PoseLog> poses;
  if (fixed) poses = std::make_unique<PoseLog>(out_dir, append);
  const auto t0 = clock::now();
  auto elapsed_ms = [&] { return std::chrono::duration<double, std::milli>(clock::now() - t0).count(); };
  struct Finish {   // the stats file is written on every exit (error or "shutting down" after a Stop)
    ScanOutput& o; std::function<double()> ms;
    RowNoise* n0; RowNoise* n1; fs::path dir;
    ~Finish() {
      try { o.write_stats(ms()); } catch (...) {}
      try {
        if (n0->frames() > 0) {
          std::ofstream f(dir / "line_test.json", std::ios::trunc);
          f << "{\n  \"frames\": " << n0->frames() << ",\n";
          n0->write("cam0", f); f << ",\n";
          n1->write("cam1", f); f << "\n}\n";
        }
      } catch (...) {}
    }
  } finish{out, elapsed_ms, &noise0, &noise1, out_dir};
  // Exposure and gain of the laser pictures: the settings', or chosen at the first station.
  LaserExposure light{cfg.capture.exposure_us, cfg.capture.gain};
  const bool chosen = a.exposure && a.exposure->has_value();
  if (chosen) light = **a.exposure;
  ctl.use_gain(light.gain);
  {
    // Before the sweep, laser and LED off: proves both cameras deliver, checks the frame size against the calibration, and
    // gives the room light, which is taken away from every laser picture of this station (nothing but the laser moves). The
    // laser is switched on after it and stays on until the scan ends.
    const bool no_room_light = cfg.peaks.laser_off_threshold > 0;
    const bool probe = servo && !pose_file.empty() && line_test_s <= 0 && cfg.io.servo_probe_exposure_us > 0;
    const bool choose = cfg.capture.auto_exposure && a.exposure && !chosen && no_room_light && probe;
    const double least = cfg.peaks.laser_off_threshold;
    std::optional<Room> snap, probe_off, dark_off;
    if (choose) {}   // after the probe
    else if (no_room_light) snap.emplace(ctl.laser_off(light.exposure_us), light.gain, least);
    else snap.emplace(ctl.snapshot(false, false), light.gain, least);
    const double dark_us = std::min(kDarkProbe / light.gain, cfg.io.servo_probe_exposure_us / 2);
    if (no_room_light && probe) probe_off.emplace(ctl.laser_off(cfg.io.servo_probe_exposure_us), light.gain, kProbeLimit);
    if (choose) dark_off.emplace(ctl.laser_off(dark_us), light.gain, least);
    const Room* room = nullptr;   // what is taken away from the pictures now: the probe has its own exposure
    if (servo) {
      servo->glide_to(cfg.io.servo_center_deg);
      std::printf("scan: LASER SWEEP: servo GPIO%d %.0f +- %.0f deg, %.1f s per cycle; centered again on Stop\n", cfg.io.servo_gpio,
                  cfg.io.servo_center_deg, cfg.io.servo_sweep_amp_deg, cfg.io.servo_sweep_period_s);
    }
    {
      const StereoPair& s = (snap ? *snap : *probe_off).off;
      require_frame_size(calib, {s.f0.img.width, s.f0.img.height}, {s.f1.img.width, s.f1.img.height});
    }
    PeakParams scan_peaks = cfg.peaks;   // a lopsided or split line still gives a point, with less weight (profile.doubtful_weight)
    scan_peaks.keep_doubtful = cfg.profile.doubtful_weight > 0;
    scan_peaks.line_support = kLineSupport;
    ProfileConfig profile = cfg.profile;
    if (no_room_light) {
      if (snap) room = &*snap;
      // The black level goes with the room light, so the weight of a point gets it back: the same line then weighs what it did, and
      // the limit for dim points (mesh/filter.cpp, web/filter.js) holds for new and old scans.
      profile.snr_black = kBlackLevel;
      scan_peaks.threshold = least;
      std::printf("scan: room light taken away with a laser-off picture, a line must stand %.0f counts and 5 times the noise above it\n", least);
    }
    std::optional<LaserRoi> roi0, roi1;
    auto line_len = [&](const CameraModel& c) { return cfg.profile.line_axis == LineAxis::Rows ? c.size.width : c.size.height; };
    if (disc && cfg.peaks.roi_margin_px > 0) {
      const double r = cfg.turntable.disc_radius_mm;   // the disc edge at table level (turntable frame z = 0)
      std::vector<cv::Vec3d> rim;
      for (int k = 0; k < 90; ++k) {
        const double a = 2 * CV_PI * k / 90;
        rim.push_back(calib.turntable->rig_from_axis * cv::Vec3d(r * std::cos(a), r * std::sin(a), 0));
      }
      roi0 = make_disc_roi(model, 0, cfg.profile.line_axis, rim, cfg.peaks.roi_margin_px);
      roi1 = make_disc_roi(model, 1, cfg.profile.line_axis, rim, cfg.peaks.roi_margin_px);
      std::printf("scan: laser search on the turntable (disc r %.0f mm, %.0f px margin; cut left, right and below it): %.0f%% / %.0f%% of the image (cam0 / cam1)\n",
                  r, cfg.peaks.roi_margin_px, 100 * roi_area_share(*roi0, line_len(model.cam0)), 100 * roi_area_share(*roi1, line_len(model.cam1)));
    }
    CamWorker cam1_worker;
    const Rigid inv = fixed ? fixed->inverse() : Rigid{};   // rig -> turntable
    uint32_t frame = poses ? poses->next_frame() : 0;
    const uint32_t first_frame = frame;
    const double t_offset_ms = poses ? poses->t_offset_ms() : 0;
    double peaks_ms = 0, profile_ms = 0, write_ms = 0, find0_ms = 0, find1_ms = 0;   // processing time per stage; their sum above 1000/fps loses frames
    auto last_report = clock::now();
    Peaks pk0, pk1;
    clock::time_point t_b;   // after the peaks of the last frame
    // Peaks of both cameras, triangulation and, with a pose, into the turntable's frame inside the crop.
    LaserSheet* sheet = nullptr;   // set after the probe, whose high exposure is no measure for the laser
    double sheet_ms = 0;
    DiscLines skip;   // capture.save_lines: what is not worth keeping
    auto points_of = [&](StereoPair& p) {
      // The two cameras are independent: cam1 runs on another core.
      cam1_worker.submit([&] {
        const auto a = clock::now();
        pk1 = find_peaks(p.f1.img, room ? &room->off.f1.img : nullptr, scan_peaks, cfg.profile.line_axis, roi1 ? &*roi1 : nullptr, room ? &room->lim1 : nullptr);
        find1_ms += std::chrono::duration<double, std::milli>(clock::now() - a).count();
      });
      const auto a0 = clock::now();
      pk0 = find_peaks(p.f0.img, room ? &room->off.f0.img : nullptr, scan_peaks, cfg.profile.line_axis, roi0 ? &*roi0 : nullptr, room ? &room->lim0 : nullptr);
      find0_ms += std::chrono::duration<double, std::milli>(clock::now() - a0).count();
      cam1_worker.wait();
      t_b = clock::now();
      ProfileResult r = build_profile(model, pk0, pk1, profile);
      if (cfg.capture.save_lines && fixed) skip = disc_lines(r.points, model, inv, cfg.turntable, cfg.profile.line_axis, pk0.size(), pk1.size());
      if (sheet) {
        const auto a = clock::now();
        r.stats.off_sheet = sheet->check(r.points);
        sheet_ms += std::chrono::duration<double, std::milli>(clock::now() - a).count();
      }
      r.stats.stray = drop_stray(r.points, cfg.profile.line_radius_mm, cfg.profile.line_neighbors);
      r.stats.trimmed = trim_line_ends(r.points, cfg.profile.line_axis, cfg.profile.line_trim, cfg.profile.line_radius_mm);
      if (sheet) sheet->learn(r.points);
      if (fixed) {   // into the turntable's frame, inside the crop
        const TurntableConfig& tc = cfg.turntable;
        for (ProfilePoint& pt : r.points) {
          const cv::Vec3d X = inv * cv::Vec3d(pt.X[0], pt.X[1], pt.X[2]);
          pt.X = cv::Vec3f(float(X[0]), float(X[1]), float(X[2]));
        }
        r.points.erase(std::remove_if(r.points.begin(), r.points.end(), [&](const ProfilePoint& pt) {
          return !in_scan(pt.X[0], pt.X[1], pt.X[2], tc);
        }), r.points.end());
      }
      return r;
    };
    auto after_settle = [] { return clock::now() + std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(kLaserSettle)); };
    // The brightness of the laser line (camera 0) on the object, counts above black; clipped lines read kClippedLight.
    auto object_light = [&](const StereoPair& p, const ProfileResult& r, std::vector<double>& to) {
      const Image16& im = p.f0.img;
      for (const ProfilePoint& pt : r.points) {
        if (!(pt.X[2] > kObjectMinZmm)) continue;
        const bool rows = cfg.profile.line_axis == LineAxis::Rows;
        const size_t i = size_t(std::lround(rows ? pt.v : pt.u));
        if (i >= pk0.size()) continue;
        to.push_back(pk0.clipped[i] ? kClippedLight : double(rows ? im.at(pk0.col[i], int(i)) : im.at(int(i), pk0.col[i])) - kBlackLevel);
      }
    };
    // The probe: from the center over the full sweep and back to the center, at a high exposure, only to see where the object is; no point is kept. The
    // laser stays on from the probe into the scan, so the scan needs no kLaserSettle of its own.
    // It passes every angle twice. To choose the exposure the second of four quarters and the third are dark, so every angle is
    // seen at both: a dark object shows in the bright pictures, a white one clips there and is measured in the dark ones.
    IoConfig sweep = cfg.io;
    bool probed = false;
    if (probe && fixed) {
      std::vector<double> seen;
      LineLight bright{cfg.io.servo_probe_exposure_us, light.gain, {}}, dark{dark_us, light.gain, {}};
      auto pass = [&](double from, double to, LineLight& l, const std::optional<Room>& off, double limit, bool keep_laser) {
        if (off) { room = &*off; scan_peaks.threshold = limit; }
        const auto t_from = clock::now() + std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(kServoTravelS));
        ctl.stream([&](StereoPair&& p) {
          const auto now = clock::now();
          if (now < t_from) return true;
          const double t = from + std::chrono::duration<double>(now - t_from).count();
          const double angle = servo_probe_angle(cfg.io, std::min(t, to));
          servo->set_angle(angle);
          const ProfileResult r = points_of(p);
          const auto high = std::count_if(r.points.begin(), r.points.end(), [](const ProfilePoint& pt) { return pt.X[2] > kObjectMinZmm; });
          if (size_t(high) >= kObjectMinPoints) seen.push_back(angle);
          if (choose) object_light(p, r, l.counts);
          return t < to;
        }, /*laser=*/true, l.exposure_us, keep_laser);
      };
      const double whole = cfg.io.servo_sweep_period_s, end = whole + kServoTravelS;   // held at the center until the servo is there
      if (choose) {
        pass(0, whole / 4, bright, probe_off, kProbeLimit, true);
        pass(whole / 4, whole * 3 / 4, dark, dark_off, least, true);
        pass(whole * 3 / 4, end, bright, probe_off, kProbeLimit, false);
        if (const auto c = choose_exposure(bright, dark, std::clamp(1e6 / cfg.capture.fps - kFrameMarginUs, 1000.0, kLongestLaserUs))) {
          light = {c->exposure_us, c->gain};
          std::printf("scan: exposure %.1f ms, gain %.1f chosen: the line on the object reads %.0f (middle) to %.0f (brightest) of 1023\n",
                      light.exposure_us / 1000, light.gain, c->middle + kBlackLevel, c->strong + kBlackLevel);
        } else
          note("exposure and gain are those of the settings: the first laser pass saw too little of the object to choose them");
        std::fflush(stdout);
        *a.exposure = light;
        ctl.use_gain(light.gain);
        snap.emplace(ctl.laser_off(light.exposure_us), light.gain, least);   // switches the laser off: it settles again below
      } else {
        pass(0, end, bright, probe_off, kProbeLimit, true);
        probed = true;
      }
      if (no_room_light) { room = &*snap; scan_peaks.threshold = least; }
      find0_ms = find1_ms = 0;   // the timings below are the scan's own
      sweep = servo_narrowed(cfg.io, seen, kSweepMarginDeg);
      std::printf("scan: probe: %s, sweep %.1f..%.1f deg\n", seen.empty() ? "no object seen" : "object found",
                  sweep.servo_center_deg - sweep.servo_sweep_amp_deg, sweep.servo_center_deg + sweep.servo_sweep_amp_deg);
    }
    // A scan of limited duration (a station of the full scan) sweeps the range with the object servo_scan_cycles times,
    // from the center and back to it: the laser never jumps, not to the object and not between stations.
    const double seconds = a.seconds > 0 && servo ? servo_scan_seconds(sweep) : a.seconds;
    // Without a probe the stream switches the laser on, and the scan (points, sweep, duration) starts kLaserSettle later.
    // After a probe the laser is on already and the servo rests at the center.
    const auto t_start = probed ? clock::now() + std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(kServoTravelS))
                                : after_settle();
    if (servo && line_test_s <= 0) sheet = a.sheet;
    if (sheet) std::printf("scan: laser axis: %s\n", sheet->axis() ? "known, pairs off the laser's sheet are dropped" : "not known yet, learned from this scan");
    std::vector<std::pair<uint32_t, StereoPair>> pictures;   // by the frame number in the points
    bool full = false;   // the point limit is reached
    std::optional<LineStripWriter> lines;
    double lines_ms = 0;
    if (cfg.capture.save_lines && line_test_s <= 0) {
      char name[40];
      std::snprintf(name, sizeof name, "station_%06u.bin", first_frame);
      try {
        if (free_space_gb(cfg.capture.lines_dir) < cfg.capture.min_free_gb) throw CaptureError("too little space left");
        lines.emplace(fs::path(cfg.capture.lines_dir) / name, snap->off.f0.img.width, snap->off.f0.img.height, cfg.profile.line_axis);
      } catch (const std::exception& e) { std::printf("scan: NOTE the laser lines of this station are not saved: %s\n", e.what()); }
    }
    out.light = light;
    std::vector<double> on_object;   // object_light of some pictures: is the exposure right here too?
    std::printf("scan: started\n");
    std::fflush(stdout);
    ctl.stream([&](StereoPair&& p) {
      const auto t_a = clock::now();
      if (t_a < t_start) return true;
      if (servo) servo->set_angle(servo_sweep_angle(sweep, std::chrono::duration<double>(t_a - t_start).count(), cfg.io.servo_center_deg));
      ProfileResult r = points_of(p);
      if (line_test_s > 0) { noise0.add(pk0); noise1.add(pk1); }
      if (fixed && a.exposure && frame % 10 == 0) object_light(p, r, on_object);
      for (ProfilePoint& pt : r.points) { pt.frame = frame; pt.color = {255, 255, 255}; }   // mono cameras: white
      if (fixed) poses->add(frame, t_offset_ms + std::chrono::duration<double, std::milli>(clock::now() - t_start).count(), fixed_axis);
      const auto t_c = clock::now();
      out.add(r);
      if (lines) {
        const auto t_l = clock::now();
        try {
          if ((frame - first_frame) % 60 == 59 && free_space_gb(cfg.capture.lines_dir) < cfg.capture.min_free_gb) throw CaptureError("too little space left");
          lines->add(frame, 0, p.f0.img, room ? &room->off.f0.img : nullptr, pk0, skip.cam0);
          lines->add(frame, 1, p.f1.img, room ? &room->off.f1.img : nullptr, pk1, skip.cam1);
        } catch (const std::exception& e) {   // the scan goes on without them
          std::printf("scan: NOTE no more laser lines are saved from picture %u on: %s\n", frame, e.what());
          lines.reset();
        }
        lines_ms += std::chrono::duration<double, std::milli>(clock::now() - t_l).count();
      }
      if ((frame - first_frame) % kLaserPictureEvery == kLaserPictureFirst) pictures.emplace_back(frame, std::move(p));   // p is done with
      ++frame;
      const auto t_d = clock::now();
      auto ms = [](clock::time_point a, clock::time_point b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
      peaks_ms += ms(t_a, t_b); profile_ms += ms(t_b, t_c); write_ms += ms(t_c, t_d);
      if (std::chrono::duration<double>(clock::now() - last_report).count() >= kStatsEverySec) {
        last_report = clock::now();
        out.write_stats(elapsed_ms());
        const double wall = std::chrono::duration<double, std::milli>(clock::now() - t_start).count();
        const uint32_t n = frame - first_frame;
        std::printf("scan: %u frames (%.1f fps), %zu points; per frame: peaks %.1f ms, profile %.1f ms, write %.1f ms, wall %.1f ms\n",
                    frame, n * 1000.0 / wall, out.points(), peaks_ms / n, profile_ms / n, write_ms / n, wall / n);
        std::printf("scan: per frame cam0 find_peaks %.1f ms; cam1 find_peaks %.1f ms; laser sheet %.2f ms\n", find0_ms / n, find1_ms / n, sheet_ms / n);
        std::fflush(stdout);
      }
      if (line_test_s > 0 && std::chrono::duration<double>(clock::now() - t_start).count() >= line_test_s) {
        std::printf("scan: line test done, %u frames\n", frame);
        std::fflush(stdout);
        return false;
      }
      if (seconds > 0 && std::chrono::duration<double>(clock::now() - t_start).count() >= seconds) {
        std::printf("scan: %.1f s done, %zu points\n", seconds, out.points());
        std::fflush(stdout);
        return false;
      }
      if (out.points() >= max_points) {   // RAM limit: end cleanly, the points so far are kept
        std::printf("scan: point limit %zu reached, stopping\n", max_points);
        std::fflush(stdout);
        full = true;
        return false;
      }
      return true;   // runs until Stop (SIGTERM -> all_off -> stream throws "shutting down"), the limit or an error
    }, /*laser=*/true, light.exposure_us);
    if (cfg.capture.auto_exposure && on_object.size() >= 300 &&
        double(std::count_if(on_object.begin(), on_object.end(), [](double c) { return c >= kClippedLight; })) > kOverexposedShare * double(on_object.size()))
      note("parts of the object are overexposed: they are brighter than what the first laser pass saw");
    if (lines) std::printf("scan: laser lines saved: %.1f MB, %.2f ms per picture\n", double(lines->bytes()) / 1e6, lines_ms / std::max(1u, frame - first_frame));
    if (sheet && sheet->fit()) {
      const LaserAxis& x = *sheet->axis();
      std::printf("scan: laser axis learned from %d pictures: they fit it to %.3f mm (95%%: %.3f mm)\n", x.planes, x.err_median_mm, x.err_p95_mm);
      try { sheet->save(laser_axis_file(cfg), calib.created); }
      catch (const std::exception& e) { std::fprintf(stderr, "scan: warning: laser axis not saved: %s\n", e.what()); }
      std::fflush(stdout);
    }
    if (no_room_light && line_test_s <= 0) {   // test record: with it the laser pictures can be worked on again later
      char name[32];
      std::snprintf(name, sizeof name, "station_%06u", first_frame);   // the first frame it belongs to
      try { write_stereo_png16(out_dir / "laser_off", name, snap->off, kKeepForScanGb); }
      catch (const std::exception& e) { std::fprintf(stderr, "scan: warning: laser-off picture not saved: %s\n", e.what()); }
    }
    for (const auto& [n, pair] : pictures) {
      char name[32];
      std::snprintf(name, sizeof name, "frame_%06u", n);
      try { write_stereo_png16(out_dir / "laser_images", name, pair, kKeepForScanGb); }
      catch (const std::exception& e) { std::fprintf(stderr, "scan: warning: laser pictures not saved: %s\n", e.what()); break; }
    }
    if (full && a.seconds > 0) {   // a station of a full scan: the stations after it would add nothing
      std::cerr << "scanner: scan: the limit of " << max_points << " points is reached: the scan ends here, what it has so far is kept\n";
      return kExitFail;
    }
  }
  return kExitOk;
}

int run_scan_pose(const Config& cfg, const fs::path& out_dir, bool bench, size_t max_points, double line_test_s, const fs::path& pose_file) {
  if (bench) return run_scan_pose_bench(cfg);
  std::unique_ptr<Servo> servo;
  if (cfg.io.servo_sweep && line_test_s <= 0) {
    try {
      servo = std::make_unique<Servo>(cfg.io);
    } catch (const std::exception& e) {
      std::cerr << "warning: laser sweep off: " << e.what() << "\n";
    }
  }
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: scan-pose: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  // The disc's pose is measured before the scan (`scanner pose`, laser off, disc still) and stays fixed: every point goes
  // into the turntable's frame with it. Without a pose file the points stay in the rig frame.
  LaserSheet sheet(cfg.profile.sheet_reject_mm);
  sheet.load(laser_axis_file(cfg), calib.created);
  std::optional<LaserExposure> exposure;
  const ScanArgs args{out_dir, pose_file, false, 0, line_test_s, max_points, &sheet, &exposure};
  int r = kExitFail;
  with_capture(cfg, cfg.capture, [&](CaptureController& ctl, Hardware&) { r = scan_pose(cfg, calib, ctl, servo.get(), args); },
               [&] { if (servo) servo->finish(cfg.io.servo_center_deg); });   // after the all-off, on every exit and on Stop
  return r;
}
}  // namespace scanner
