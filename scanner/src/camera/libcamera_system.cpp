#include "camera/libcamera_system.hpp"
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <libcamera/libcamera.h>
#include "camera/libcamera_camera.hpp"
#include "common/errors.hpp"
namespace scanner {
LibcameraSystem::LibcameraSystem(const std::string& libcamera_config_file) {
  if (!libcamera_config_file.empty()) {
    std::error_code ec;
    if (std::filesystem::is_regular_file(libcamera_config_file, ec))
      ::setenv("LIBCAMERA_RPI_CONFIG_FILE", libcamera_config_file.c_str(), 1);
    else
      std::cerr << "warning: libcamera config " << libcamera_config_file
                << " not found: using libcamera's default camera timeout\n";
  }
  ::setenv("LIBCAMERA_LOG_LEVELS", "*:WARN", 0);   // keep stdout parseable; a user setting wins
  auto cm = std::make_unique<libcamera::CameraManager>();
  const int r = cm->start();
  if (r < 0) throw HardwareError(std::string("cannot start libcamera CameraManager: ") + std::strerror(-r));
  cm_ = std::shared_ptr<libcamera::CameraManager>(std::move(cm));   // destructor stops it
}

LibcameraSystem::~LibcameraSystem() = default;

std::vector<std::string> LibcameraSystem::camera_ids() const {
  std::vector<std::string> ids;
  for (const auto& c : cm_->cameras()) ids.push_back(c->id());
  return ids;
}

std::unique_ptr<Camera> LibcameraSystem::open(const std::string& id_match, int cam_index) {
  std::shared_ptr<libcamera::Camera> found;
  int matches = 0;
  std::string all;
  for (const auto& c : cm_->cameras()) {
    all += (all.empty() ? "" : ", ") + c->id();
    if (c->id().find(id_match) != std::string::npos) { found = c; ++matches; }
  }
  const std::string tag = "cam" + std::to_string(cam_index);
  if (matches == 0)
    throw HardwareError("no camera for " + tag + ": no libcamera id contains '" + id_match + "' (available: " +
                        (all.empty() ? "none" : all) + ")");
  if (matches > 1)
    throw HardwareError(tag + ": several camera ids contain '" + id_match + "' (available: " + all + ")");
  return std::make_unique<LibcameraCamera>(cm_, found, cam_index);
}
}  // namespace scanner
