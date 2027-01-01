#include "common/config.hpp"
#include <cmath>
#include <cstdio>
#include <fstream>
#include <set>
#include <nlohmann/json.hpp>
#include "common/errors.hpp"

namespace scanner {
namespace {
using json = nlohmann::json;

// Walks one JSON object against a known schema; finish() rejects keys that were never read.
class Reader {
public:
  Reader(const json& obj, std::string path, const std::string& file) : obj_(obj), path_(std::move(path)), file_(file) {
    if (!obj.is_object()) fail(path_.empty() ? "<root>" : path_, "expected an object");
  }
  std::string full(const std::string& key) const { return path_.empty() ? key : path_ + "." + key; }
  [[noreturn]] void fail(const std::string& key, const std::string& what) const {
    throw ConfigError("key '" + key + "' in " + file_ + ": " + what);
  }
  const json* find(const std::string& key) {
    seen_.insert(key);
    auto it = obj_.find(key);
    return it == obj_.end() ? nullptr : &*it;
  }
  void get(const std::string& key, double& out) {
    if (auto* v = find(key)) { if (!v->is_number()) fail(full(key), "expected a number"); out = v->get<double>(); }
  }
  void get(const std::string& key, int& out) {
    if (auto* v = find(key)) { if (!v->is_number_integer()) fail(full(key), "expected an integer"); out = v->get<int>(); }
  }
  void get(const std::string& key, bool& out) {
    if (auto* v = find(key)) { if (!v->is_boolean()) fail(full(key), "expected true or false"); out = v->get<bool>(); }
  }
  void get(const std::string& key, std::string& out) {
    if (auto* v = find(key)) { if (!v->is_string()) fail(full(key), "expected a string"); out = v->get<std::string>(); }
  }
  void get(const std::string& key, std::vector<double>& out) {
    if (auto* v = find(key)) {
      if (!v->is_array()) fail(full(key), "expected a list of numbers");
      out.clear();
      for (const json& e : *v) {
        if (!e.is_number()) fail(full(key), "expected a list of numbers");
        out.push_back(e.get<double>());
      }
    }
  }
  // null means NaN (nlohmann serializes NaN as null).
  void get_nan(const std::string& key, double& out) {
    if (auto* v = find(key)) {
      if (v->is_null()) out = NAN;
      else if (v->is_number()) out = v->get<double>();
      else fail(full(key), "expected a number or null");
    }
  }
  template <class E>
  void get_enum(const std::string& key, E& out, std::initializer_list<std::pair<const char*, E>> choices) {
    if (auto* v = find(key)) {
      std::string names;
      if (v->is_string()) {
        for (auto& c : choices) if (v->get<std::string>() == c.first) { out = c.second; return; }
      }
      for (auto& c : choices) names += (names.empty() ? "\"" : "|\"") + std::string(c.first) + "\"";
      fail(full(key), "expected one of " + names);
    }
  }
  // Settings of earlier versions: they do nothing any more, but the file on a scanner outlives the updates.
  void ignore(std::initializer_list<const char*> keys) { seen_.insert(keys.begin(), keys.end()); }
  Reader section(const std::string& key) {
    auto* v = find(key);
    static const json empty = json::object();
    return Reader(v ? *v : empty, full(key), file_);
  }
  void finish() const {
    for (auto it = obj_.begin(); it != obj_.end(); ++it)
      if (!seen_.count(it.key()))
        throw ConfigError("unknown key '" + full(it.key()) + "' in " + file_);
  }
private:
  const json& obj_; std::string path_; const std::string& file_; std::set<std::string> seen_;
};
}  // namespace

Config load_config(const std::filesystem::path& file) {
  const std::string name = file.string();
  std::ifstream in(file);
  if (!in) throw ConfigError("cannot open config file " + name);
  json root;
  try { root = json::parse(in); }
  catch (const json::parse_error& e) { throw ConfigError("cannot parse config file " + name + ": " + e.what()); }

  Config c;
  Reader top(root, "", name);
  {
    auto r = top.section("capture"); auto& x = c.capture;
    r.get("exposure_us", x.exposure_us); r.get("calib_exposure_us", x.calib_exposure_us); r.get("calib_gain", x.calib_gain); r.get("gain", x.gain); r.get("fps", x.fps);
    r.get("auto_exposure", x.auto_exposure);
    r.get("pair_tolerance_us", x.pair_tolerance_us);
    r.get("frame_timeout_ms", x.frame_timeout_ms); r.get("led_for_calib", x.led_for_calib);
    r.get("min_free_gb", x.min_free_gb); r.get("save_lines", x.save_lines); r.get("lines_dir", x.lines_dir); r.get("sessions_dir", x.sessions_dir);
    r.get("calib_dir", x.calib_dir); r.get("libcamera_config", x.libcamera_config);
    r.ignore({"rotate_deg", "frames_per_set", "rgb_camera"});
    r.finish();
  }
  {
    auto r = top.section("turntable"); auto& x = c.turntable;
    r.get("enabled", x.enabled); r.get("dots", x.dots); r.get("index_every", x.index_every);
    r.get("ring_radius_mm", x.ring_radius_mm); r.get("ring_z_mm", x.ring_z_mm); r.get("dot_radius_mm", x.dot_radius_mm);
    r.get("index_radius_mm", x.index_radius_mm); r.get("bevel_deg", x.bevel_deg); r.get("min_contrast", x.min_contrast);
    r.get("exposure_us", x.exposure_us); r.get("gain", x.gain); r.get("crop_radius_mm", x.crop_radius_mm); r.get("crop_z_min_mm", x.crop_z_min_mm); r.get("drop_disc_mm", x.drop_disc_mm); r.get("crop_z_max_mm", x.crop_z_max_mm); r.get("disc_radius_mm", x.disc_radius_mm); r.get("pose_min_arc_deg", x.pose_min_arc_deg); r.get("min_dots", x.min_dots); r.get("motion_margin_px", x.motion_margin_px); r.get("sigma_px", x.sigma_px);
    r.get("calib_min_turn_deg", x.calib_min_turn_deg); r.get("calib_max_seconds", x.calib_max_seconds); r.get("pose_frames", x.pose_frames); r.get("pose_still_deg", x.pose_still_deg); r.get("pose_still_mm", x.pose_still_mm); r.get("pose_timeout_s", x.pose_timeout_s);
    r.ignore({"wobble_smooth_s", "min_step_deg", "roi_extra_mm"});
    r.finish();
    if (!(x.pose_min_arc_deg >= 0 && x.pose_min_arc_deg < 360)) throw ConfigError(name + ": turntable needs 0 <= pose_min_arc_deg < 360");
    if (x.dots < 12 || x.min_dots < 6 || !(x.sigma_px > 0) || !(x.motion_margin_px > 0))
      throw ConfigError(name + ": turntable needs dots >= 12, min_dots >= 6, sigma_px > 0 and motion_margin_px > 0");
  }
  {
    auto r = top.section("io"); auto& x = c.io;
    r.get("pwm_sysfs", x.pwm_sysfs); r.get("pwm_device_suffix", x.pwm_device_suffix);
    r.get("pwm_channel", x.pwm_channel); r.get("gpio_chip_label", x.gpio_chip_label);
    r.get("laser_gpio", x.laser_gpio); r.get("led_gpio", x.led_gpio);
    r.get("trigger_mode_param", x.trigger_mode_param);
    r.get("servo_pwm_channel", x.servo_pwm_channel); r.get("servo_gpio", x.servo_gpio);
    r.get("servo_pulse_min_us", x.servo_pulse_min_us); r.get("servo_pulse_max_us", x.servo_pulse_max_us);
    r.get("servo_range_deg", x.servo_range_deg); r.get("servo_pwm_hz", x.servo_pwm_hz);
    r.get("servo_sweep", x.servo_sweep); r.get("servo_center_deg", x.servo_center_deg);
    r.get("servo_sweep_amp_deg", x.servo_sweep_amp_deg); r.get("servo_sweep_period_s", x.servo_sweep_period_s);
    r.get("servo_probe_exposure_us", x.servo_probe_exposure_us);
    r.get("servo_scan_cycles", x.servo_scan_cycles);
    r.get("cam0_id_match", x.cam0_id_match); r.get("cam1_id_match", x.cam1_id_match);
    r.finish();
    if (!(x.servo_pulse_min_us >= 400 && x.servo_pulse_max_us > x.servo_pulse_min_us && x.servo_pulse_max_us <= 2600 &&
          x.servo_range_deg > 0 && x.servo_range_deg <= 360 && x.servo_pwm_hz >= 50 && x.servo_pwm_hz <= 333 && x.servo_sweep_amp_deg >= 0 &&
          x.servo_center_deg - x.servo_sweep_amp_deg >= 0 && x.servo_center_deg + x.servo_sweep_amp_deg <= x.servo_range_deg &&
          x.servo_sweep_period_s > 0.2 && x.servo_probe_exposure_us >= 0 && x.servo_probe_exposure_us <= 100000 && x.servo_scan_cycles >= 1) ||
        x.servo_pwm_channel == x.pwm_channel)
      throw ConfigError(name + ": io servo needs 400 <= servo_pulse_min_us < servo_pulse_max_us <= 2600, 0 < servo_range_deg <= 360, 50 <= servo_pwm_hz <= 333, a sweep (servo_center_deg +- servo_sweep_amp_deg) inside 0..servo_range_deg, servo_sweep_period_s > 0.2, 0 <= servo_probe_exposure_us <= 100000, servo_scan_cycles >= 1 and a channel other than pwm_channel");
  }
  {
    auto r = top.section("board"); auto& x = c.board;
    r.get("cols", x.cols); r.get("rows", x.rows); r.get("square_x_mm", x.square_x_mm);
    r.get("square_y_mm", x.square_y_mm); r.get("marker_ratio", x.marker_ratio);
    r.get("dictionary", x.dictionary); r.get("legacy_pattern", x.legacy_pattern);
    r.finish();
  }
  {
    auto r = top.section("limits"); auto& x = c.limits;
    r.get("max_cam_rms_px", x.max_cam_rms_px); r.get("max_stereo_rms_px", x.max_stereo_rms_px);
    r.get("axis_angle_deg", x.axis_angle_deg); r.get("axis_angle_tol_deg", x.axis_angle_tol_deg);
    r.get("min_coverage", x.min_coverage); r.get("min_corners", x.min_corners);
    r.get("min_images_per_cam", x.min_images_per_cam); r.get("min_pairs", x.min_pairs);
    r.get("outlier_factor", x.outlier_factor);
    r.finish();
  }
  {
    auto r = top.section("peaks"); auto& x = c.peaks;
    r.get("threshold", x.threshold); r.get("laser_off_threshold", x.laser_off_threshold); r.get("min_contrast", x.min_contrast);
    r.get("second_peak_ratio", x.second_peak_ratio); r.get("split_radius", x.split_radius);
    r.get("far_peak_ratio", x.far_peak_ratio); r.get("max_asymmetry", x.max_asymmetry);
    r.get("asym_slack", x.asym_slack); r.get("max_run", x.max_run);
    r.get_enum("method", x.method, {{"centroid", PeakMethod::Centroid}, {"gauss3", PeakMethod::Gauss3}, {"auto", PeakMethod::Auto}, {"steger", PeakMethod::Steger}});
    r.get("steger_sigma", x.steger_sigma); r.get_nan("steger_along", x.steger_along); r.get("line_pieces", x.line_pieces);
    r.get("auto_fwhm", x.auto_fwhm); r.get("reject_saturated", x.reject_saturated); r.get("tail_level", x.tail_level); r.get("smooth_px", x.smooth_px); r.get("roi_margin_px", x.roi_margin_px);
    r.get("sat_level", x.sat_level); r.get_nan("sat_max_fwhm", x.sat_max_fwhm);
    r.ignore({"roi_z_min_mm", "roi_z_max_mm"});
    r.finish();
    if (!(x.steger_sigma >= 0.8 && x.steger_sigma <= 8)) throw ConfigError(name + ": peaks.steger_sigma must be 0.8..8");
    if (!(std::isnan(x.steger_along) || x.steger_along == 0 || (x.steger_along >= 0.5 && x.steger_along <= 8))) throw ConfigError(name + ": peaks.steger_along must be null (as steger_sigma), 0 (none) or 0.5..8");
    if (!(x.line_pieces == 0 || (x.line_pieces >= 2 && x.line_pieces <= 4))) throw ConfigError(name + ": peaks.line_pieces must be 0 (off) or 2..4");
    if (!(x.laser_off_threshold >= 0 && x.laser_off_threshold < 1023)) throw ConfigError(name + ": peaks.laser_off_threshold must be 0 (off) or up to 1022");
    if (!(c.turntable.drop_disc_mm >= 0 && c.turntable.drop_disc_mm <= 20)) throw ConfigError(name + ": turntable.drop_disc_mm must be 0 (off) to 20");
  }
  {
    auto r = top.section("profile"); auto& x = c.profile;
    r.get_enum("line_axis", x.line_axis, {{"rows", LineAxis::Rows}, {"cols", LineAxis::Cols}});
    r.get("match_radius_px", x.match_radius_px); r.get("doubtful_weight", x.doubtful_weight); r.get("snr_ref", x.snr_ref); r.get("max_gap_mm", x.max_gap_mm);
    r.get("line_neighbors", x.line_neighbors); r.get("line_radius_mm", x.line_radius_mm); r.get("line_trim", x.line_trim); r.get("sheet_reject_mm", x.sheet_reject_mm);
    r.ignore({"plane_reject_sigma", "plane_reject_mm", "swept_laser", "ransac_inlier_mm", "ransac_iters"});
    r.finish();
  }
  {
    auto r = top.section("web"); auto& x = c.web;
    r.get("bench", x.bench);
    r.finish();
  }
  {
    auto r = top.section("motor"); auto& x = c.motor;
    r.get("device", x.device); r.get("step_deg", x.step_deg); r.get("firmware", x.firmware); r.get("tilt_ratio", x.tilt_ratio); r.get("tilt_deg_per_s", x.tilt_deg_per_s);
    r.get("scan_tilts_deg", x.scan_tilts_deg); r.get("tilt_scan_cycles", x.tilt_scan_cycles);
    r.get("tilt_min_deg", x.tilt_min_deg); r.get("tilt_max_deg", x.tilt_max_deg);
    r.finish();
    if (!(x.step_deg > 0 && x.step_deg < 45)) throw ConfigError(name + ": motor.step_deg must be above 0 and below 45");
    if (!(x.tilt_ratio >= 1 && x.tilt_ratio <= 200)) throw ConfigError(name + ": motor.tilt_ratio must be 1..200");
    if (!(x.tilt_deg_per_s >= 1 && x.tilt_deg_per_s <= 90)) throw ConfigError(name + ": motor.tilt_deg_per_s must be 1..90");
    if (!(x.tilt_min_deg >= -90 && x.tilt_min_deg <= 0 && x.tilt_max_deg >= 0 && x.tilt_max_deg <= 90))
      throw ConfigError(name + ": motor.tilt_min_deg must be -90..0 and motor.tilt_max_deg 0..90");
    if (const std::string e = scan_tilts_error(x); !e.empty()) throw ConfigError(name + ": motor.scan_tilts_deg: " + e);
    if (!(x.tilt_scan_cycles >= 1 && x.tilt_scan_cycles <= 20)) throw ConfigError(name + ": motor.tilt_scan_cycles must be 1..20");
  }
  top.finish();
  return c;
}
std::string scan_tilts_error(const MotorConfig& m) {
  constexpr double kSmallest = 5;   // web/align.js takes a station within 3 deg of level for a level one
  if (m.scan_tilts_deg.size() > 4) return "at most 4 tilt angles";
  char b[96];
  for (double a : m.scan_tilts_deg) {
    if (!(a >= m.tilt_min_deg && a <= m.tilt_max_deg)) {
      std::snprintf(b, sizeof b, "tilt angles must be from %g to %g deg", m.tilt_min_deg, m.tilt_max_deg);
      return b;
    }
    if (std::abs(a) < kSmallest) return "a tilt angle must be at least 5 deg";
  }
  return "";
}
Config load_config_or_defaults(const std::filesystem::path& file, std::string& error) {
  error.clear();
  try { return load_config(file); } catch (const std::exception& e) { error = e.what(); return {}; }
}
}  // namespace scanner
