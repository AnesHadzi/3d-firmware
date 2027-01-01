#pragma once
#include <filesystem>
#include <string>
#include <vector>
#include "laser/peaks.hpp"
namespace scanner {
struct CaptureConfig {
  double exposure_us = 8000; double calib_exposure_us = 10000; double calib_gain = 1.0; double gain = 6.0; double fps = 10;
  bool auto_exposure = true;   // scan: exposure and gain of the laser pictures from the first laser pass of the first station, one pair for the whole scan; false: exposure_us and gain
  int pair_tolerance_us = 1000; int frame_timeout_ms = 2000; bool led_for_calib = false;
  double min_free_gb = 1.0;
  bool save_lines = false;   // scan: also keep the pixels around the laser line of every picture (storage/line_strips.hpp), for tests on a computer
  std::string lines_dir = "/var/lib/scanner/laser_lines";   // ... here, on the disk: about 1 GB for 45 stations. The scan's folder has a link to it, the next scan that saves lines replaces them
  std::string sessions_dir = "/var/lib/scanner/sessions";
  std::string calib_dir = "/var/lib/scanner/calib";
  std::string libcamera_config = "/etc/scanner/libcamera-timeout.yaml";
};
inline constexpr const char* kScanTimeFile = "scan_time.json";   // in the scan's folder: {"seconds": ...}, start to the end of the last station
struct IoConfig {
  std::string pwm_sysfs = "/sys/class/pwm"; std::string pwm_device_suffix = "1f00098000.pwm"; int pwm_channel = 2;
  std::string gpio_chip_label = "pinctrl-rp1"; int laser_gpio = 23; int led_gpio = 24;
  std::string trigger_mode_param = "/sys/module/imx296/parameters/trigger_mode";
  std::string cam0_id_match = "i2c@88000"; std::string cam1_id_match = "i2c@80000";
  // Hobby servo (laser sweep): hardware PWM channel 0 = GPIO12 (switched to PWM at run time with pinctrl).
  // The pulse is linear in the angle: 0 deg = servo_pulse_min_us, servo_range_deg = servo_pulse_max_us.
  int servo_pwm_channel = 0; int servo_gpio = 12;
  double servo_pulse_min_us = 600.0, servo_pulse_max_us = 2400.0, servo_range_deg = 180.0;
  double servo_pwm_hz = 50.0;   // pulses per second: 50 for an analog servo, more only for a digital one rated for it
  // scan: sweep the laser with the servo . Triangle wave
  // center +- amp, one full cycle (center -> center+amp -> center-amp -> center) in period seconds; it starts and ends at the center.
  bool servo_sweep = true; double servo_center_deg = 30.0, servo_sweep_amp_deg = 10.0, servo_sweep_period_s = 4.0;
  // scan with a pose: first one pass over the full sweep at this exposure (no points saved) finds where the object is,
  // and the sweep is limited to it. 0: no probe, always the full sweep.
  double servo_probe_exposure_us = 16000.0;
  int servo_scan_cycles = 3;   // scan: sweep cycles at every station (more cycles: more points, longer scan)
};
struct BoardConfig {
  int cols = 11, rows = 8; double square_x_mm = 22.0, square_y_mm = 22.0; double marker_ratio = 0.75;
  std::string dictionary = "DICT_4X4_1000"; bool legacy_pattern = false;
};
struct CalibLimits {
  double max_cam_rms_px = 0.3, max_stereo_rms_px = 0.5, axis_angle_deg = 24.0, axis_angle_tol_deg = 5.0;
  double min_coverage = 0.75; int min_corners = 12; int min_images_per_cam = 10; int min_pairs = 8;
  double outlier_factor = 3.0;
};
struct ProfileConfig {
  LineAxis line_axis = LineAxis::Rows; double match_radius_px = 3.0;
  double max_gap_mm = 0.15;       // the largest distance between the two camera rays of a pair (0.006 mm on average); a pair further apart is a wrong one
  double snr_ref = 400;           // scan: a peak dimmer than this many counts (10-bit) counts with (peak / this)^2 of its weight: dark surfaces keep their points but weigh less (0 = all peaks equal)
  double snr_black = 0;           // set by the scan, not in scanner.json: counts added to a peak's height for snr_ref where the black level was taken away with the room light
  double doubtful_weight = 0.25;  // scan: a Split or Lopsided peak is kept at this share of its weight instead of being dropped (0 = drop)
  int line_neighbors = 2;         // scan: a point needs this many others of its laser line within line_radius_mm, else it floats and is dropped (0 = off)
  double line_radius_mm = 0.8;
  int line_trim = 2;              // scan: points dropped at each end of every piece of a laser line (a gap of rows or a jump over line_radius_mm), where edge noise sits (0 = off)
  double sheet_reject_mm = 0.3;   // laser moved by the servo: a pair further than this from the picture's own laser sheet is dropped (reflections); nearer ones weigh less with the distance (0 = off)
};
// Web UI. bench: the Preview page (live views, focusing) and its API; on for prototypes, off in shipped scanners.
struct WebConfig { bool bench = true; };
// Turntable pose from the white dots on its bevel (scan: points leave the Pi in the turntable's frame).
// The geometry numbers are the printed disc's CAD values; `turntable-calib` refines every dot from one turn.
struct TurntableConfig {
  bool enabled = true;                // use the pose when calib.json holds a turntable calibration (else rig-frame points)
  int dots = 72, index_every = 18;    // dots on the bevel, every index_every-th is the larger index dot
  double ring_radius_mm = 87.5, ring_z_mm = -2.5, dot_radius_mm = 2.0, index_radius_mm = 2.75, bevel_deg = 45;
  double min_contrast = 4;            // counts a dot must rise above its surroundings (measured: about 5 at 2 ms, 30 at 10 ms, no lamp)
  double exposure_us = 10000, gain = 6.0;   // turntable-calib: the dots need light, the camera board does not (own settings)
  double drop_disc_mm = 0.8;   // a scan keeps no points lower than this over the disc: they are the disc (0.5 mm and less) and only fill the RAM; 0 = keep them
  double crop_radius_mm = 100, crop_z_min_mm = -1, crop_z_max_mm = 250;   // points outside this cylinder over the disc are dropped (desk, stand, far single-camera outliers)
  double disc_radius_mm = 90;   // the turntable disc (diameter 180): the laser search is cut left, right and below its edge in the picture
  int min_dots = 8;                   // dots over both cameras for a pose
  double motion_margin_px = 16;       // search window beyond the dot's size: what the pose prediction may be off
  double sigma_px = 0.15;             // assumed noise of a dot center (weights, reported uncertainty)
  double calib_min_turn_deg = 340;    // turntable-calib stops after this much turn
  double calib_max_seconds = 180;     // ... or this long
  int pose_frames = 30;               // pose: this many frames are averaged once the disc stands still
  double pose_still_deg = 0.1, pose_still_mm = 0.2;   // pose: the disc counts as still when the first and the second half of those frames agree this well (turn, shift)
  double pose_timeout_s = 60;         // pose: gives up after this long without a still disc
  double pose_min_arc_deg = 90;       // pose: the dots must cover at least this much of the ring (dots on one side fix the tilt badly)
};
// The turntable motor board (SKR Pico on USB, pico/main.py).
struct MotorConfig {
  std::string device = "/dev/scanner-motor";
  double step_deg = 30;   // scan: the disc turns this much between stations (below 45: the pose tells quarter turns apart)
  std::string firmware = "/usr/share/scanner/pico/main.py";   // installed on the board when its version differs
  double tilt_ratio = 16;   // tilt gearbox: motor turns per turn of the arm
  std::vector<double> scan_tilts_deg;   // scan: one more full turn at each of these tilt angles (none = level only), if the scan names none
  double tilt_min_deg = -30, tilt_max_deg = 30;   // the arm never leaves this range; the tilt calibration covers it
  int tilt_scan_cycles = 1;   // laser sweep cycles per station on the tilted turns (level: io.servo_scan_cycles)
  double tilt_deg_per_s = 30;   // speed of the arm (the board allows 1.5 motor turns per second at most)
};
struct Config {
  CaptureConfig capture; IoConfig io; BoardConfig board; CalibLimits limits; PeakParams peaks; ProfileConfig profile;
  WebConfig web; TurntableConfig turntable; MotorConfig motor;
};
// Why these angles cannot be scanned, "" if they can: at most 4, in the safe range, none so small that it is the level turn again.
std::string scan_tilts_error(const MotorConfig& m);
// Throws ConfigError naming the file and the key. Missing keys keep defaults; unknown keys are errors.
Config load_config(const std::filesystem::path& file);
// For the web server, which must come up in any case: a file that cannot be read gives the defaults, and why in `error` (else "").
Config load_config_or_defaults(const std::filesystem::path& file, std::string& error);
}
