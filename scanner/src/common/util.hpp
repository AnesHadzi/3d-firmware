#pragma once
#include <chrono>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>
namespace scanner {
// Writes <file>.tmp and renames it, so that a reader never sees half a file. Makes the folders above it. Throws CaptureError.
void write_file(const std::filesystem::path& file, std::string_view data);
std::string read_file(const std::filesystem::path& file);   // "" if it cannot be read
std::string read_word(const std::filesystem::path& file);   // the first word of a small file such as a sysfs attribute, "" if there is none
std::string local_time(const char* strftime_format, std::chrono::system_clock::time_point t = std::chrono::system_clock::now());
std::string trim(std::string s);                            // without white space and NULs at both ends
double median(std::vector<double> v);                       // between the middle two of an even number; 0 of none
}  // namespace scanner
