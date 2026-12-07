#pragma once
#include <cstdint>
#include "common/image.hpp"
namespace scanner {
struct Frame { int cam = 0; int64_t ts_ns = 0; uint32_t sequence = 0; Image16 img; };
struct StereoPair { Frame f0, f1; int64_t dt_ns() const { return f1.ts_ns - f0.ts_ns; } };
}
