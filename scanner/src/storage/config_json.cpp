#include "storage/config_json.hpp"
#include <cmath>
namespace scanner {
namespace {
const char* method_name(PeakMethod m) {
  switch (m) { case PeakMethod::Gauss3: return "gauss3"; case PeakMethod::Auto: return "auto"; case PeakMethod::Steger: return "steger"; default: return "centroid"; }
}
}  // namespace
nlohmann::json config_to_json(const Config& c) {
  using nlohmann::json;
  const auto& cap = c.capture; const auto& io = c.io; const auto& b = c.board; const auto& l = c.limits;
  const auto& p = c.peaks; const auto& pr = c.profile;
  json j;
  j["capture"] = {{"exposure_us", cap.exposure_us}, {"calib_exposure_us", cap.calib_exposure_us}, {"calib_gain", cap.calib_gain}, {"gain", cap.gain}, {"auto_exposure", cap.auto_exposure}, {"fps", cap.fps},
                  {"pair_tolerance_us", cap.pair_tolerance_us},
                  {"frame_timeout_ms", cap.frame_timeout_ms}, {"led_for_calib", cap.led_for_calib},
                  {"min_free_gb", cap.min_free_gb}, {"save_lines", cap.save_lines}, {"lines_dir", cap.lines_dir}, {"sessions_dir", cap.sessions_dir},
                  {"calib_dir", cap.calib_dir}, {"libcamera_config", cap.libcamera_config}};
  j["io"] = {{"pwm_sysfs", io.pwm_sysfs}, {"pwm_device_suffix", io.pwm_device_suffix}, {"pwm_channel", io.pwm_channel},
             {"gpio_chip_label", io.gpio_chip_label}, {"laser_gpio", io.laser_gpio}, {"led_gpio", io.led_gpio},
             {"trigger_mode_param", io.trigger_mode_param}, {"cam0_id_match", io.cam0_id_match},
             {"cam1_id_match", io.cam1_id_match}, {"servo_pwm_channel", io.servo_pwm_channel},
             {"servo_gpio", io.servo_gpio}, {"servo_pulse_min_us", io.servo_pulse_min_us},
             {"servo_pulse_max_us", io.servo_pulse_max_us}, {"servo_range_deg", io.servo_range_deg}, {"servo_pwm_hz", io.servo_pwm_hz},
             {"servo_sweep", io.servo_sweep}, {"servo_center_deg", io.servo_center_deg},
             {"servo_sweep_amp_deg", io.servo_sweep_amp_deg}, {"servo_sweep_period_s", io.servo_sweep_period_s},
             {"servo_probe_exposure_us", io.servo_probe_exposure_us},
             {"servo_scan_cycles", io.servo_scan_cycles}};
  j["board"] = {{"cols", b.cols}, {"rows", b.rows}, {"square_x_mm", b.square_x_mm}, {"square_y_mm", b.square_y_mm},
                {"marker_ratio", b.marker_ratio}, {"dictionary", b.dictionary}, {"legacy_pattern", b.legacy_pattern}};
  j["limits"] = {{"max_cam_rms_px", l.max_cam_rms_px}, {"max_stereo_rms_px", l.max_stereo_rms_px},
                 {"axis_angle_deg", l.axis_angle_deg}, {"axis_angle_tol_deg", l.axis_angle_tol_deg},
                 {"min_coverage", l.min_coverage}, {"min_corners", l.min_corners},
                 {"min_images_per_cam", l.min_images_per_cam}, {"min_pairs", l.min_pairs},
                 {"outlier_factor", l.outlier_factor}};
  j["peaks"] = {{"threshold", p.threshold}, {"laser_off_threshold", p.laser_off_threshold}, {"min_contrast", p.min_contrast}, {"second_peak_ratio", p.second_peak_ratio},
                {"split_radius", p.split_radius}, {"far_peak_ratio", p.far_peak_ratio},
                {"max_asymmetry", p.max_asymmetry}, {"asym_slack", p.asym_slack}, {"max_run", p.max_run},
                {"method", method_name(p.method)}, {"auto_fwhm", p.auto_fwhm}, {"sat_level", p.sat_level},
                {"reject_saturated", p.reject_saturated}, {"tail_level", p.tail_level}, {"smooth_px", p.smooth_px}, {"steger_sigma", p.steger_sigma}, {"roi_margin_px", p.roi_margin_px}};
  j["peaks"]["steger_along"] = std::isnan(p.steger_along) ? json(nullptr) : json(p.steger_along);
  j["peaks"]["line_pieces"] = p.line_pieces;
  j["peaks"]["sat_max_fwhm"] = std::isnan(p.sat_max_fwhm) ? json(nullptr) : json(p.sat_max_fwhm);
  j["profile"] = {{"line_axis", pr.line_axis == LineAxis::Rows ? "rows" : "cols"},
                  {"match_radius_px", pr.match_radius_px}, {"doubtful_weight", pr.doubtful_weight}, {"snr_ref", pr.snr_ref}, {"max_gap_mm", pr.max_gap_mm}, {"line_neighbors", pr.line_neighbors}, {"line_radius_mm", pr.line_radius_mm}, {"line_trim", pr.line_trim}, {"sheet_reject_mm", pr.sheet_reject_mm}};
  const TurntableConfig& t = c.turntable;
  j["turntable"] = {{"enabled", t.enabled}, {"dots", t.dots}, {"index_every", t.index_every},
                    {"ring_radius_mm", t.ring_radius_mm}, {"ring_z_mm", t.ring_z_mm}, {"dot_radius_mm", t.dot_radius_mm},
                    {"index_radius_mm", t.index_radius_mm}, {"bevel_deg", t.bevel_deg}, {"min_contrast", t.min_contrast},
                    {"exposure_us", t.exposure_us}, {"gain", t.gain}, {"crop_radius_mm", t.crop_radius_mm}, {"crop_z_min_mm", t.crop_z_min_mm}, {"drop_disc_mm", t.drop_disc_mm}, {"crop_z_max_mm", t.crop_z_max_mm}, {"disc_radius_mm", t.disc_radius_mm}, {"pose_min_arc_deg", t.pose_min_arc_deg}, {"min_dots", t.min_dots}, {"motion_margin_px", t.motion_margin_px}, {"sigma_px", t.sigma_px},
                    {"calib_min_turn_deg", t.calib_min_turn_deg}, {"calib_max_seconds", t.calib_max_seconds},
                    {"pose_frames", t.pose_frames}, {"pose_still_deg", t.pose_still_deg}, {"pose_still_mm", t.pose_still_mm}, {"pose_timeout_s", t.pose_timeout_s}};
  const MotorConfig& mo = c.motor;
  j["motor"] = {{"device", mo.device}, {"step_deg", mo.step_deg}, {"firmware", mo.firmware}, {"tilt_ratio", mo.tilt_ratio},
                {"tilt_deg_per_s", mo.tilt_deg_per_s}, {"tilt_min_deg", mo.tilt_min_deg}, {"tilt_max_deg", mo.tilt_max_deg}, {"scan_tilts_deg", mo.scan_tilts_deg}, {"tilt_scan_cycles", mo.tilt_scan_cycles}};
  j["web"] = {{"bench", c.web.bench}};
  return j;
}
}  // namespace scanner
