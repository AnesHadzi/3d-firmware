#pragma once
#include <chrono>
#include <string>
namespace scanner::web {
// UTC, "YYYY-MM-DDTHH:MM:SSZ".
std::string iso8601(std::chrono::system_clock::time_point t);
inline std::string iso8601_now() { return iso8601(std::chrono::system_clock::now()); }
}  // namespace scanner::web
