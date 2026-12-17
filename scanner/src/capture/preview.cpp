#include "capture/preview.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <ctime>
#include <fstream>
#include <thread>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "common/errors.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
namespace scanner {
namespace {
using clk = std::chrono::steady_clock;

// The image as a CV_16UC1 header over its data (no copy).
cv::Mat as_mat(const Image16& img) {
  return cv::Mat(img.height, img.width, CV_16UC1, const_cast<uint16_t*>(img.data.data()));
}
cv::Mat to8(const cv::Mat& m16) {   // 0..1023 -> 0..255
  cv::Mat m8;
  m16.convertTo(m8, CV_8U, 0.25);
  return m8;
}

void write_atomic(const fs::path& file, const void* data, size_t n) {
  const fs::path tmp = file.string() + ".tmp";
  {
    std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
    out.write(static_cast<const char*>(data), std::streamsize(n));
    if (!out) throw CaptureError("cannot write " + tmp.string());
  }
  std::error_code ec;
  fs::rename(tmp, file, ec);
  if (ec) throw CaptureError("cannot rename " + tmp.string() + ": " + ec.message());
}
void write_atomic(const fs::path& file, const std::string& s) { write_atomic(file, s.data(), s.size()); }

std::string read_small(const fs::path& f) {
  std::ifstream in(f, std::ios::binary);
  if (!in) return "";
  return std::string(std::istreambuf_iterator<char>(in), {});
}

std::string save_stamp() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  const int ms = int(std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count() % 1000);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[40];
  std::strftime(buf, sizeof buf, "%Y%m%d-%H%M%S", &tm);
  char out[48];
  std::snprintf(out, sizeof out, "%s-%03d", buf, ms);
  return out;
}

// Age of a file's mtime, or nullopt if it does not exist.
std::optional<std::chrono::milliseconds> file_age(const fs::path& f) {
  std::error_code ec;
  const auto t = fs::last_write_time(f, ec);
  if (ec) return std::nullopt;
  return std::chrono::duration_cast<std::chrono::milliseconds>(fs::file_time_type::clock::now() - t);
}
void touch(const fs::path& f) {
  { std::ofstream(f, std::ios::app); }
  std::error_code ec;
  fs::last_write_time(f, fs::file_time_type::clock::now(), ec);
}
}  // namespace

ImageStats image_stats(const Image16& img) {
  std::array<long, 1024> hist{};
  double sum = 0;
  for (uint16_t v : img.data) { ++hist[std::min<uint16_t>(v, 1023)]; sum += v; }
  ImageStats s;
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

double sharpness(const Image16& img) {
  if (img.width < 3 || img.height < 3) return 0;
  int w = img.width / 3, h = img.height / 3;
  cv::Rect roi(w, h, w, h);
  if (w < 3 || h < 3) roi = cv::Rect(0, 0, img.width, img.height);
  cv::Mat lap;
  cv::Laplacian(to8(as_mat(img)(roi)), lap, CV_32F);
  cv::Scalar mean, dev;
  cv::meanStdDev(lap, mean, dev);
  return dev[0] * dev[0];
}

cv::Mat preview_view(const Image16& img, bool mark_clipped, bool zoom) {
  if (img.empty()) return {};
  const cv::Mat full = as_mat(img);
  const cv::Size half(std::max(1, img.width / 2), std::max(1, img.height / 2));
  cv::Mat m16 = full, small16;
  if (zoom) {   // the middle quarter, 1:1
    const cv::Rect mid((img.width - half.width) / 2, (img.height - half.height) / 2, half.width, half.height);
    small16 = full(mid).clone();
    m16 = small16;
  } else {
    cv::resize(m16, small16, half, 0, 0, cv::INTER_AREA);
  }
  cv::Mat view = to8(small16);
  if (mark_clipped) {
    cv::Mat clip = m16 >= 1023, clip_small;   // any clipped pixel marks its half-size pixel: thin lines stay visible
    if (zoom) clip_small = clip;
    else cv::resize(clip, clip_small, half, 0, 0, cv::INTER_AREA);
    cv::Mat bgr;
    cv::cvtColor(view, bgr, cv::COLOR_GRAY2BGR);
    bgr.setTo(cv::Scalar(0, 0, 255), clip_small > 0);
    view = bgr;
  }
  return view;
}

PreviewControl parse_preview_control(const std::string& text, const PreviewControl& base) {
  PreviewControl c = base;
  json j;
  try { j = json::parse(text); } catch (const json::exception&) { return c; }
  if (!j.is_object()) return c;
  if (j.contains("exp_us") && j["exp_us"].is_number()) c.exp_us = j["exp_us"].get<double>();
  if (j.contains("gain") && j["gain"].is_number()) c.gain = j["gain"].get<double>();
  if (j.contains("save") && j["save"].is_number_integer()) c.save = j["save"].get<int>();
  if (j.contains("mark_clipped") && j["mark_clipped"].is_boolean()) c.mark_clipped = j["mark_clipped"].get<bool>();
  if (j.contains("zoom") && j["zoom"].is_boolean()) c.zoom = j["zoom"].get<bool>();
  if (!std::isfinite(c.exp_us)) c.exp_us = base.exp_us;
  if (!std::isfinite(c.gain)) c.gain = base.gain;
  c.exp_us = std::clamp(c.exp_us, kPreviewMinExpUs, kPreviewMaxExpUs);
  c.gain = std::clamp(c.gain, kPreviewMinGain, kPreviewMaxGain);
  return c;
}

double preview_fps(double exp_us, double max_fps) {
  return std::min(max_fps, 1e6 / (exp_us + 2000.0));
}

void run_preview(Camera& cam0, Camera& cam1, PulseSource& pulses, const PreviewOptions& o,
                 const PreviewControl& initial, const std::function<bool()>& should_stop) {
  std::error_code ec;
  fs::create_directories(o.dir, ec);
  if (ec) throw CaptureError("cannot create " + o.dir.string() + ": " + ec.message());
  const fs::path ctl_file = o.dir / "control.json", alive = o.dir / "alive";
  for (const char* f : {"cam0.jpg", "cam1.jpg", "stats.json"}) fs::remove(o.dir / f, ec);
  touch(alive);

  Camera* cams[2] = {&cam0, &cam1};
  PreviewControl cur = initial;
  int saved_counter = initial.save;
  std::optional<fs::file_time_type> ctl_mtime;
  struct PulsesOff { PulseSource& p; ~PulsesOff() { try { p.stop(); } catch (...) {} } } off{pulses};
  auto start_pulses = [&] { pulses.start(preview_fps(cur.exp_us, o.max_fps), cur.exp_us); };

  std::optional<Frame> latest[2];
  ImageStats st[2];
  double sharp[2] = {0, 0};
  clk::time_point last_frame[2];
  json saved = nullptr;
  bool save_pending = false;
  // Measured rates over the last second: frames the cameras delivered (capture) and views written (view).
  int n_cap[2] = {0, 0}, n_view = 0;
  double cap_fps[2] = {0, 0}, view_fps = 0;
  clk::time_point rate_t0 = clk::now();
  auto restart_clock = [&] { last_frame[0] = last_frame[1] = clk::now(); };

  start_pulses();
  restart_clock();
  while (!(should_stop && should_stop())) {
    // 1. control.json from the server
    if (const auto t = fs::last_write_time(ctl_file, ec); !ec && (!ctl_mtime || *ctl_mtime != t)) {
      ctl_mtime = t;
      const PreviewControl next = parse_preview_control(read_small(ctl_file), cur);
      if (next.gain != cur.gain) {
        pulses.stop();
        cam0.stop();
        cam1.stop();
        CameraSettings s;
        s.gain = next.gain;
        cam0.start(s);
        cam1.start(s);
        cur = next;
        start_pulses();
        restart_clock();
      } else if (next.exp_us != cur.exp_us) {
        pulses.stop();
        cur = next;
        start_pulses();
        restart_clock();
      }
      cur.save = next.save;
      cur.mark_clipped = next.mark_clipped;
      cur.zoom = next.zoom;
      if (next.save > saved_counter) {
        saved_counter = next.save;
        save_pending = true;   // done below, once both cameras have a frame
      }
    }
    // 2. the page went away
    if (const auto age = file_age(alive); !age || *age > o.idle_exit) break;
    // 3. frames: keep the newest of each camera
    bool fresh[2] = {false, false};
    for (int i = 0; i < 2; ++i)
      while (auto f = cams[i]->wait_frame(std::chrono::milliseconds(0))) { latest[i] = std::move(*f); fresh[i] = true; ++n_cap[i]; }
    if (!fresh[0] && !fresh[1]) {
      if (auto f = cam0.wait_frame(std::chrono::milliseconds(25))) { latest[0] = std::move(*f); fresh[0] = true; ++n_cap[0]; }
    }
    const auto now = clk::now();
    for (int i = 0; i < 2; ++i) {
      if (!fresh[i]) {
        if (now - last_frame[i] > o.frame_timeout)
          throw CaptureError("no frames from cam" + std::to_string(i) + " for " +
                             std::to_string(o.frame_timeout.count()) +
                             " ms: is the trigger wired to both cameras (GPIO18 -> XTR) and the camera connected?");
        continue;
      }
      last_frame[i] = now;
      latest[i]->cam = i;
      const cv::Mat view = preview_view(latest[i]->img, cur.mark_clipped, cur.zoom);
      std::vector<uint8_t> jpg;
      cv::imencode(".jpg", view, jpg, {cv::IMWRITE_JPEG_QUALITY, 75});
      write_atomic(o.dir / ("cam" + std::to_string(i) + ".jpg"), jpg.data(), jpg.size());
      if (i == 0) ++n_view;
      st[i] = image_stats(latest[i]->img);
      sharp[i] = sharpness(latest[i]->img);
    }
    if (save_pending && latest[0] && latest[1]) {
      save_pending = false;
      fs::create_directories(o.save_dir, ec);
      const std::string stamp = save_stamp();
      json files = json::array();
      for (int i = 0; i < 2; ++i) {
        const std::string name = stamp + "_cam" + std::to_string(i) + ".png";
        write_png16(o.save_dir / name, latest[i]->img);
        files.push_back(name);
      }
      saved = {{"files", files}, {"exp_us", cur.exp_us}, {"gain", cur.gain}};
      fresh[0] = true;   // publish the new stats
    }
    if (const double dt_s = std::chrono::duration<double>(now - rate_t0).count(); dt_s >= 1.0) {
      for (int i = 0; i < 2; ++i) { cap_fps[i] = n_cap[i] / dt_s; n_cap[i] = 0; }
      view_fps = n_view / dt_s;
      n_view = 0;
      rate_t0 = now;
      fresh[0] = true;   // publish the new rates even when no frame arrived
    }
    if (fresh[0] || fresh[1]) {
      json cj = json::array();
      for (int i = 0; i < 2; ++i) {
        if (!latest[i]) { cj.push_back(nullptr); continue; }
        cj.push_back({{"seq", latest[i]->sequence}, {"mean", st[i].mean}, {"p99", st[i].p99},
                      {"clipped", st[i].clipped}, {"sharpness", sharp[i]},
                      {"width", latest[i]->img.width}, {"height", latest[i]->img.height}});
      }
      // Time between the two cameras' frames of one pulse; null while the newest frames belong to different pulses.
      json dt = nullptr;
      if (latest[0] && latest[1]) {
        const double d_us = double(latest[1]->ts_ns - latest[0]->ts_ns) / 1000.0;
        if (std::abs(d_us) < 0.5e6 / preview_fps(cur.exp_us, o.max_fps)) dt = d_us;
      }
      json j{{"cams", cj}, {"exp_us", cur.exp_us}, {"gain", cur.gain}, {"fps", preview_fps(cur.exp_us, o.max_fps)},
             {"dt_us", dt}, {"capture_fps", cap_fps[0]}, {"capture_fps_cam1", cap_fps[1]}, {"view_fps", view_fps},
             {"saved", saved}, {"save_pending", save_pending}};
      write_atomic(o.dir / "stats.json", j.dump());
    }
  }
}
}  // namespace scanner
