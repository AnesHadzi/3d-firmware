#pragma once
// Whether the cameras still stand as the calibration found them. Every dot measurement says it; the web page then asks for a
// calibration. Kept as <calib_dir>/cameras_moved.json with the calibration it speaks of: a new calibration ends it.
// The turntable calibration's own look (turntable.cam1_turn) counts until the next one: a pose after it compares with its dots.
#include <filesystem>
#include <optional>
#include "calib/calib_file.hpp"
namespace scanner {
// Warming up turns them by up to 0.07 deg (27 of 28 saved scans, 2026-12); a bump on 2027-01-01 by 0.10.
constexpr double kCamsMovedDeg = 0.09;
struct CamerasMoved { std::optional<double> deg; };   // no value: further than the dots can tell
// turn_deg: how far the cameras have turned against each other; nullopt: too far to measure. Within kCamsMovedDeg takes the note away.
void note_cameras(const std::filesystem::path& calib_dir, const CalibFile& calib, std::optional<double> turn_deg);
std::optional<CamerasMoved> cameras_moved(const std::filesystem::path& calib_dir, const CalibFile& calib);
}  // namespace scanner
