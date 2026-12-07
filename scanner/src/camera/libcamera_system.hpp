#pragma once
// Only built with SCANNER_WITH_LIBCAMERA.
#include <memory>
#include <string>
#include <vector>
#include "camera/camera.hpp"
namespace libcamera { class CameraManager; }
namespace scanner {
// Owns the libcamera CameraManager (one per process). Sets LIBCAMERA_RPI_CONFIG_FILE before starting it.
// Cameras opened here keep the manager alive, so they may outlive this object.
class LibcameraSystem {
public:
  explicit LibcameraSystem(const std::string& libcamera_config_file);   // throws HardwareError
  ~LibcameraSystem();
  std::vector<std::string> camera_ids() const;
  // Opens the camera whose id contains id_match; throws HardwareError listing available ids.
  std::unique_ptr<Camera> open(const std::string& id_match, int cam_index);
private:
  std::shared_ptr<libcamera::CameraManager> cm_;
};
}  // namespace scanner
