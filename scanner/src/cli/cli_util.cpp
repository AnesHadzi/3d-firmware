#include "cli/cli_util.hpp"
#include "cli/hw_lock.hpp"
#include <algorithm>
#include <ctime>
#include <fstream>
#include <iostream>
#include <regex>
#include <sstream>
#include <nlohmann/json.hpp>
#include "capture/capture_controller.hpp"
#include "cli/hardware.hpp"
#include "cli/signals.hpp"
#include "common/errors.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
bool parse_type(const std::string& s, FrameType& t) {
  for (FrameType c : {FrameType::Calib, FrameType::LaserOn, FrameType::LaserOff, FrameType::Marker, FrameType::Snapshot})
    if (s == to_string(c)) { t = c; return true; }
  return false;
}
}  // namespace

std::vector<PairDir> list_pairs(const fs::path& session) {
  static const std::regex re(R"(^(\d{4,})_([a-z_]+?)(?:_step(\d+))?_(\d+)$)");
  std::vector<PairDir> out;
  std::error_code ec;
  for (fs::directory_iterator it(session, ec), end; !ec && it != end; it.increment(ec)) {
    if (!it->is_directory()) continue;
    const std::string name = it->path().filename().string();
    std::smatch m;
    if (!std::regex_match(name, m, re)) continue;
    PairDir p;
    if (!parse_type(m[2].str(), p.type)) continue;
    p.dir = it->path();
    p.number = std::stoi(m[1].str());
    p.step = m[3].matched ? std::stoi(m[3].str()) : -1;
    p.index = std::stoi(m[4].str());
    out.push_back(std::move(p));
  }
  if (ec) throw CaptureError("cannot list " + session.string() + ": " + ec.message());
  std::sort(out.begin(), out.end(), [](const PairDir& a, const PairDir& b) { return a.number < b.number; });
  return out;
}

std::map<int, std::map<int, StopPair>> group_stops(const std::vector<PairDir>& pairs) {
  // Split the session (sorted by number) into runs: one stop-set invocation is a contiguous block of folders of one
  // step (laser_on..., laser_off..., marker...). Another step, a calib pair, or a laser_on after the run's laser_off
  // / marker folders (or with a non-increasing index) starts a new run.
  struct Entry { const PairDir* on = nullptr; const PairDir* off = nullptr; };
  std::vector<std::map<std::pair<int, int>, Entry>> runs;   // per run: (step, index) -> folders
  int run_step = -2, last_on_index = -1;
  bool past_on = false;
  for (const PairDir& p : pairs) {
    const bool stop_type = p.step >= 0 && (p.type == FrameType::LaserOn || p.type == FrameType::LaserOff ||
                                           p.type == FrameType::Marker);
    if (!stop_type) { run_step = -2; continue; }
    const bool is_on = p.type == FrameType::LaserOn;
    if (p.step != run_step || (is_on && (past_on || p.index <= last_on_index))) {
      runs.emplace_back();
      run_step = p.step;
      last_on_index = -1;
      past_on = false;
    }
    Entry& e = runs.back()[{p.step, p.index}];
    if (is_on) { e.on = &p; last_on_index = p.index; }
    else {
      past_on = true;
      if (p.type == FrameType::LaserOff) e.off = &p;
    }
  }
  // Newest laser_on per (step, index) wins; its laser_off must come from the same run, after it.
  std::map<std::pair<int, int>, size_t> newest_on;
  std::map<std::pair<int, int>, bool> any_off;
  for (size_t r = 0; r < runs.size(); ++r)
    for (const auto& [key, e] : runs[r]) {
      if (e.on) newest_on[key] = r;
      if (e.off) any_off[key] = true;
    }
  std::map<int, std::map<int, StopPair>> g;
  for (const auto& [key, r] : newest_on) {
    const Entry& e = runs[r].at(key);
    StopPair sp{e.on->dir, {}};
    if (e.off && e.off->number > e.on->number) sp.off = e.off->dir;
    else if (any_off.count(key)) {
      std::cerr << "warning: step " << key.first << " index " << key.second << ": " << e.on->dir.filename().string()
                << " has no laser_off from the same stop-set (partly failed re-take?): skipped\n";
      continue;
    }
    g[key.first][key.second] = std::move(sp);
  }
  return g;
}

std::pair<Peaks, Peaks> stop_peaks(const StopPair& sp, const Config& cfg) {
  Peaks out[2];
  for (int c = 0; c < 2; ++c) {
    const std::string f = "cam" + std::to_string(c) + ".png";
    const Image16 on = read_png16(sp.on / f);
    Image16 off;
    if (!sp.off.empty()) off = read_png16(sp.off / f);
    if (!off.empty() && (off.width != on.width || off.height != on.height))
      throw CaptureError("image size mismatch: " + (sp.on / f).string() + " vs " + (sp.off / f).string());
    out[c] = find_peaks(on, off.empty() ? nullptr : &off, cfg.peaks, cfg.profile.line_axis);
  }
  return {std::move(out[0]), std::move(out[1])};
}

fs::path laser_axis_file(const Config& cfg) { return fs::path(cfg.capture.calib_dir) / "laser_axis.json"; }
fs::path calib_file(const Config& cfg) { return fs::path(cfg.capture.calib_dir) / "calib.json"; }

std::string local_stamp(const char* fmt) {
  std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[64];
  std::strftime(buf, sizeof buf, fmt, &tm);
  return buf;
}

void write_text_file(const fs::path& file, const std::string& text) {
  std::error_code ec;
  if (file.has_parent_path()) fs::create_directories(file.parent_path(), ec);
  fs::path tmp = file;
  tmp += ".tmp";
  {
    std::ofstream o(tmp, std::ios::trunc);
    o << text;
    if (!o.flush()) throw CaptureError("cannot write " + tmp.string());
  }
  fs::rename(tmp, file, ec);
  if (ec) throw CaptureError("cannot rename " + tmp.string() + " to " + file.string() + ": " + ec.message());
}

void record_camera_ids(const fs::path& session_dir, const std::string& id0, const std::string& id1) {
  const fs::path f = session_dir / "session.json";
  nlohmann::json j;
  {
    std::ifstream in(f);
    if (!in) throw CaptureError("cannot read " + f.string());
    try { in >> j; } catch (const std::exception& e) { throw CaptureError("cannot parse " + f.string() + ": " + e.what()); }
  }
  const nlohmann::json ids = {{"cam0", id0}, {"cam1", id1}};
  if (j.contains("camera_ids") && !j["camera_ids"].is_null()) {
    if (j["camera_ids"] != ids)
      std::cerr << "warning: camera ids differ from those recorded in " << f.string() << " (" << j["camera_ids"].dump()
                << " vs " << ids.dump() << ")\n";
    return;
  }
  j["camera_ids"] = ids;
  write_text_file(f, j.dump(2) + "\n");
}

void with_capture(const Config& cfg, const CaptureConfig& cap,
                  const std::function<void(CaptureController&, Hardware&)>& body, const std::function<void()>& on_stop) {
  HwLock lock;   // before opening anything: another command or the web UI may be using the hardware
  Hardware hw = open_hardware(cfg);
  struct Finish {   // runs after the controller (and its all-off) on every exit
    Hardware& hw;
    ~Finish() {
      if (hw.cam0) hw.cam0->stop();
      if (hw.cam1) hw.cam1->stop();
      warn_if_pwm_enabled(hw.pwm_channel_dir);
    }
  } finish{hw};
  CaptureController ctl(*hw.cam0, *hw.cam1, *hw.pulses, *hw.laser, *hw.led, cap);
  auto stop_all = [&] {
    ctl.all_off();
    if (on_stop) try { on_stop(); } catch (...) {}
  };
  SignalCleanupScope sig(stop_all);
  try {
    ctl.start_cameras();
    body(ctl, hw);
  } catch (...) {
    stop_all();   // before the scope clears the signal cleanup: no window with the laser on and no handler
    throw;
  }
  stop_all();
}
}  // namespace scanner
