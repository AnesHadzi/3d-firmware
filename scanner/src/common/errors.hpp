#pragma once
#include <stdexcept>
namespace scanner {
struct ConfigError : std::runtime_error { using std::runtime_error::runtime_error; };
struct HardwareError : std::runtime_error { using std::runtime_error::runtime_error; };
struct CaptureError : std::runtime_error { using std::runtime_error::runtime_error; };
struct CalibError : std::runtime_error { using std::runtime_error::runtime_error; };
}
