#pragma once
#include <filesystem>
namespace scanner {
// Reads /sys/module/imx296/parameters/trigger_mode. Returns false if the file is missing.
bool trigger_mode_enabled(const std::filesystem::path& param);
// Writes 1 if it is 0. Throws HardwareError with a hint (modprobe option, permissions) if missing or not writable.
void ensure_trigger_mode(const std::filesystem::path& param);
}
