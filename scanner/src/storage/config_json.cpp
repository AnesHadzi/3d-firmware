#include "storage/config_json.hpp"
#include <cmath>
namespace scanner {
namespace {
const char* method_name(PeakMethod m) {
  switch (m) { case PeakMethod::Gauss3: return "gauss3"; case PeakMethod::Auto: return "auto"; default: return "centroid"; }
}
}  // namespace
nlohmann::json config_to_json(const Config& c) {
  using nlohmann::json;
  const auto& cap = c.capture; const auto& io = c.io; const auto& b = c.board; const auto& l = c.limits;
  const auto& p = c.peaks; const auto& pr = c.profile;
  json j;
  j["capture"] = {{"exposure_us", cap.exposure_us}, {"gain", cap.gain}, {"fps", cap.fps},
                  {"frames_per_set", cap.frames_per_set}, {"pair_tolerance_us", cap.pair_tolerance_us},
                  {"frame_timeout_ms", cap.frame_timeout_ms}, {"led_for_calib", cap.led_for_calib},
                  {"min_free_gb", cap.min_free_gb}, {"sessions_dir", cap.sessions_dir},
                  {"calib_dir", cap.calib_dir}, {"libcamera_config", cap.libcamera_config},
                  {"rotate_deg", cap.rotate_deg}};
  j["io"] = {{"pwm_sysfs", io.pwm_sysfs}, {"pwm_device_suffix", io.pwm_device_suffix}, {"pwm_channel", io.pwm_channel},
             {"gpio_chip_label", io.gpio_chip_label}, {"laser_gpio", io.laser_gpio}, {"led_gpio", io.led_gpio},
             {"trigger_mode_param", io.trigger_mode_param}, {"cam0_id_match", io.cam0_id_match},
             {"cam1_id_match", io.cam1_id_match}};
  j["board"] = {{"cols", b.cols}, {"rows", b.rows}, {"square_x_mm", b.square_x_mm}, {"square_y_mm", b.square_y_mm},
                {"marker_ratio", b.marker_ratio}, {"dictionary", b.dictionary}, {"legacy_pattern", b.legacy_pattern}};
  j["limits"] = {{"max_cam_rms_px", l.max_cam_rms_px}, {"max_stereo_rms_px", l.max_stereo_rms_px},
                 {"axis_angle_deg", l.axis_angle_deg}, {"axis_angle_tol_deg", l.axis_angle_tol_deg},
                 {"min_coverage", l.min_coverage}, {"min_corners", l.min_corners},
                 {"min_images_per_cam", l.min_images_per_cam}, {"min_pairs", l.min_pairs},
                 {"outlier_factor", l.outlier_factor}};
  j["peaks"] = {{"threshold", p.threshold}, {"min_contrast", p.min_contrast}, {"second_peak_ratio", p.second_peak_ratio},
                {"split_radius", p.split_radius}, {"far_peak_ratio", p.far_peak_ratio},
                {"max_asymmetry", p.max_asymmetry}, {"asym_slack", p.asym_slack}, {"max_run", p.max_run},
                {"method", method_name(p.method)}, {"auto_fwhm", p.auto_fwhm}, {"sat_level", p.sat_level}};
  j["peaks"]["sat_max_fwhm"] = std::isnan(p.sat_max_fwhm) ? json(nullptr) : json(p.sat_max_fwhm);
  j["profile"] = {{"line_axis", pr.line_axis == LineAxis::Rows ? "rows" : "cols"},
                  {"match_radius_px", pr.match_radius_px}, {"plane_reject_sigma", pr.plane_reject_sigma},
                  {"ransac_inlier_mm", pr.ransac_inlier_mm}, {"ransac_iters", pr.ransac_iters}};
  return j;
}
}  // namespace scanner
