#pragma once
#include <cmath>
#include <cstring>
namespace scanner::mesh {
// Four floats handled at once: NEON on the scanner, SSE on a PC (GCC and Clang make both of the same code).
using F4 = float __attribute__((vector_size(16)));
inline F4 load3(const float* p) { return F4{p[0], p[1], p[2], 0}; }
inline F4 load4(const float* p) { F4 v; std::memcpy(&v, p, sizeof v); return v; }
inline void store4(float* p, F4 v) { std::memcpy(p, &v, sizeof v); }
inline float dot3(F4 a, F4 b) { const F4 m = a * b; return m[0] + m[1] + m[2]; }
}  // namespace scanner::mesh
