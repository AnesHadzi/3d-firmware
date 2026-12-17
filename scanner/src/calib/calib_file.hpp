#pragma once
#include <filesystem>
#include <optional>
#include <string>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "turntable/calib_data.hpp"
namespace scanner {
struct CalibFile {
  int version = 1; std::string created, software_version; BoardConfig board; StereoModel model;
  double rms0 = 0, rms1 = 0, rms_stereo = 0, baseline_mm = 0, axis_angle_deg = 0;
  std::optional<Plane> laser_plane; std::string plane_date;
  std::optional<TurntableCalib> turntable;   // dot table and axis of the turntable (scanner turntable-calib)
};
void save_calib(const std::filesystem::path& file, const CalibFile& c);   // keeps an existing file as calib_<timestamp>.json
CalibFile load_calib(const std::filesystem::path& file);                  // throws CalibError naming the file
// The calibration only fits frames of the size it was made with: throws CalibError telling to recalibrate when a
// camera's frame size differs.
void require_frame_size(const CalibFile& c, cv::Size cam0, cv::Size cam1);
}
