#pragma once
#include <filesystem>
#include <string>
#include <vector>
#include "laser/peaks.hpp"
namespace scanner {
struct CaptureConfig {
  double exposure_us = 8000; double calib_exposure_us = 10000; double calib_gain = 1.0; double gain = 6.0; double fps = 10; int frames_per_set = 3;
  int pair_tolerance_us = 1000; int frame_timeout_ms = 2000; bool led_for_calib = false;
  double min_free_gb = 1.0;
  std::string sessions_dir = "/var/lib/scanner/sessions";
  std::string calib_dir = "/var/lib/scanner/calib";
  bool rgb_camera = false;   // an RGB camera is fitted and gives the point colors (not supported yet: no RGB camera is available, every scan point is white)
  std::string libcamera_config = "/etc/scanner/libcamera-timeout.yaml";
};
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
  // scan: sweep the laser with the servo (needs the servo; also turns profile.swept_laser on). Triangle wave
  // center +- amp, one full cycle (center-amp -> center+amp -> center-amp) in period seconds; on Stop the servo goes to center.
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
  LineAxis line_axis = LineAxis::Rows; double match_radius_px = 3.0; double plane_reject_sigma = 3.0;
  double plane_reject_mm = 0.5;   // a pair further than max(sigma * plane rms, this) from the laser plane is dropped (reflections, second bounce in holes); the rest is moved onto the plane
  bool swept_laser = false;       // scan: the laser plane moves (by hand or a mechanism): the calibrated plane is not used, points come from the two cameras alone (a pair whose rays pass further apart than max_gap_mm is dropped) and the laser is searched in the whole turntable volume
  double max_gap_mm = 0.15;       // swept laser: the largest distance between the two camera rays of a pair (measured with the plane: 0.006 mm on average)
  double snr_ref = 400;           // scan: a peak dimmer than this many counts (10-bit) counts with (peak / this)^2 of its weight: dark surfaces keep their points but weigh less (0 = all peaks equal)
  double doubtful_weight = 0.25;  // scan: a Split or Lopsided peak is kept at this share of its weight instead of being dropped (0 = drop)
  int line_neighbors = 2;         // scan: a point needs this many others of its laser line within line_radius_mm, else it floats and is dropped (0 = off)
  double line_radius_mm = 0.8;
  int line_trim = 2;              // scan: points dropped at each end of every piece of a laser line (a gap of rows or a jump over line_radius_mm), where edge noise sits (0 = off)
  double sheet_reject_mm = 0.3;   // laser moved by the servo: a pair further than this from the picture's own laser sheet is dropped (reflections); nearer ones weigh less with the distance (0 = off)
  double ransac_inlier_mm = 0.1; int ransac_iters = 500;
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
  double min_step_deg = 0.08;     // UNUSED since 0.2.59 (the pose is fixed per scan; kept so older config files load). Was: a frame adds points only when the disc has turned this much (or moved 0.1 mm) since the last frame that did: a disc held still adds nothing (0 = every frame; a swept laser always adds every frame)
  double wobble_smooth_s = 0.4;   // UNUSED since 0.2.59 (kept so older config files load). Was: tilt and shift of the disc are smoothed over about this many seconds (in the disc's frame), only the turn is fitted each frame (0 = off)
  double crop_radius_mm = 100, crop_z_min_mm = -1, crop_z_max_mm = 250;   // points outside this cylinder over the disc are dropped (desk, stand, far single-camera outliers)
  double disc_radius_mm = 90;   // the turntable disc (diameter 180): the swept-laser search is cut left, right and below its edge in the picture
  double roi_extra_mm = 20;   // the laser search (image ROI) covers the crop cylinder plus this much all round, so the ROI stays a little bigger than the volume kept; widen the crop when the disc tilts. < 0: ROI from the depth range instead (peaks.roi_z_*)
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
  std::vector<double> scan_tilts_deg;   // scan: one more full turn at each of these tilt angles (none = level only)
  int tilt_scan_cycles = 1;   // laser sweep cycles per station on the tilted turns (level: io.servo_scan_cycles)
  double tilt_deg_per_s = 10;   // speed of the arm (the board also stops at 1 motor turn per second)
};
struct Config {
  CaptureConfig capture; IoConfig io; BoardConfig board; CalibLimits limits; PeakParams peaks; ProfileConfig profile;
  WebConfig web; TurntableConfig turntable; MotorConfig motor;
};
// Throws ConfigError naming the file and the key. Missing keys keep defaults; unknown keys are errors.
Config load_config(const std::filesystem::path& file);
}
