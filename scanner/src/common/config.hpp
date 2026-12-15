#pragma once
#include <filesystem>
#include <string>
#include "laser/peaks.hpp"
namespace scanner {
struct CaptureConfig {
  double exposure_us = 2000; double gain = 1.0; double fps = 10; int frames_per_set = 3;
  int pair_tolerance_us = 1000; int frame_timeout_ms = 2000; bool led_for_calib = false;
  double min_free_gb = 1.0;
  int rotate_deg = 0;   // camera output turned clockwise: 0, 90, 180 or 270 (both cameras)
  std::string sessions_dir = "/var/lib/scanner/sessions";
  std::string calib_dir = "/var/lib/scanner/calib";
  std::string libcamera_config = "/etc/scanner/libcamera-timeout.yaml";
};
struct IoConfig {
  std::string pwm_sysfs = "/sys/class/pwm"; std::string pwm_device_suffix = "1f00098000.pwm"; int pwm_channel = 2;
  std::string gpio_chip_label = "pinctrl-rp1"; int laser_gpio = 23; int led_gpio = 24;
  std::string trigger_mode_param = "/sys/module/imx296/parameters/trigger_mode";
  std::string cam0_id_match = "i2c@88000"; std::string cam1_id_match = "i2c@80000";
};
struct BoardConfig {
  int cols = 11, rows = 8; double square_x_mm = 22.0, square_y_mm = 22.0; double marker_ratio = 0.75;
  std::string dictionary = "DICT_4X4_1000"; bool legacy_pattern = false;
};
struct CalibLimits {
  double max_cam_rms_px = 0.3, max_stereo_rms_px = 0.5, axis_angle_deg = 60.0, axis_angle_tol_deg = 5.0;
  double min_coverage = 0.75; int min_corners = 12; int min_images_per_cam = 10; int min_pairs = 8;
  double outlier_factor = 3.0;
};
struct ProfileConfig {
  LineAxis line_axis = LineAxis::Cols; double match_radius_px = 3.0; double plane_reject_sigma = 3.0;
  double ransac_inlier_mm = 0.1; int ransac_iters = 500;
};
// Web UI. bench: the Preview page (live views, focusing) and its API; on for prototypes, off in shipped scanners.
struct WebConfig { bool bench = true; };
struct Config {
  CaptureConfig capture; IoConfig io; BoardConfig board; CalibLimits limits; PeakParams peaks; ProfileConfig profile;
  WebConfig web;
};
// Throws ConfigError naming the file and the key. Missing keys keep defaults; unknown keys are errors.
Config load_config(const std::filesystem::path& file);
}
