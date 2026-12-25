#pragma once
#include <filesystem>
#include <string>
namespace scanner {
// The VERSION = "..." of a firmware source, "" if there is none.
std::string firmware_version(const std::string& source);
// Writes source_file to the board as main.py if the board runs another version. True if it did.
bool ensure_firmware(const std::filesystem::path& device, const std::filesystem::path& source_file);
}  // namespace scanner
