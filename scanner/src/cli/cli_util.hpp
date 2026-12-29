#pragma once
// Helpers shared by the CLI commands.
#include <filesystem>
#include <functional>
#include <string>
#include "common/config.hpp"
namespace scanner {
class CaptureController;
struct Hardware;

std::filesystem::path laser_axis_file(const Config& cfg);   // <calib_dir>/laser_axis.json (learned by scans)
std::filesystem::path calib_file(const Config& cfg);   // <calib_dir>/calib.json
// Adds "camera_ids": {"cam0": id0, "cam1": id1} to session.json if absent; warns if it differs.
void record_camera_ids(const std::filesystem::path& session_dir, const std::string& id0, const std::string& id1);
// Opens the hardware, starts both cameras and runs body with the controller. Every exit switches laser and LED
// off, stops the PWM (also on SIGINT/SIGTERM/SIGHUP/SIGQUIT) and warns if the PWM channel is still enabled afterwards.
void with_capture(const Config& cfg, const CaptureConfig& cap,
                  const std::function<void(CaptureController&, Hardware&)>& body,
                  const std::function<void()>& on_stop = {});   // on_stop: runs after the all-off on every exit, also on a signal (scan: servo to center)
}  // namespace scanner
