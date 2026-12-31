#pragma once
#include <array>
#include <cmath>
#include <cstddef>
namespace scanner::mesh {
using M3 = std::array<double, 9>;   // row by row
using V3 = std::array<double, 3>;
struct Move { M3 R{1, 0, 0, 0, 1, 0, 0, 0, 1}; V3 t{0, 0, 0}; };
inline M3 rot_exp(double x, double y, double z) {
  const double a = std::hypot(x, y, z);
  if (a < 1e-12) return {1, 0, 0, 0, 1, 0, 0, 0, 1};
  x /= a; y /= a; z /= a;
  const double c = std::cos(a), s = std::sin(a), t = 1 - c;
  return {t * x * x + c, t * x * y - s * z, t * x * z + s * y, t * x * y + s * z, t * y * y + c, t * y * z - s * x, t * x * z - s * y, t * y * z + s * x, t * z * z + c};
}
inline V3 rot_log(const M3& R) {
  V3 v{(R[7] - R[5]) / 2, (R[2] - R[6]) / 2, (R[3] - R[1]) / 2};
  const double s = std::hypot(v[0], v[1], v[2]), a = std::atan2(s, (R[0] + R[4] + R[8] - 1) / 2);
  if (s >= 1e-12) for (double& q : v) q *= a / s;
  return v;
}
inline M3 mul(const M3& A, const M3& B) {
  M3 R;
  for (size_t i = 0; i < 3; i++) for (size_t j = 0; j < 3; j++) R[i * 3 + j] = A[i * 3] * B[j] + A[i * 3 + 1] * B[3 + j] + A[i * 3 + 2] * B[6 + j];
  return R;
}
inline V3 mul(const M3& A, const V3& v) { return {A[0] * v[0] + A[1] * v[1] + A[2] * v[2], A[3] * v[0] + A[4] * v[1] + A[5] * v[2], A[6] * v[0] + A[7] * v[1] + A[8] * v[2]}; }
inline V3 mul_t(const M3& A, const V3& v) { return {A[0] * v[0] + A[3] * v[1] + A[6] * v[2], A[1] * v[0] + A[4] * v[1] + A[7] * v[2], A[2] * v[0] + A[5] * v[1] + A[8] * v[2]}; }
inline V3 move_point(const Move& T, const V3& v) { const V3 p = mul(T.R, v); return {p[0] + T.t[0], p[1] + T.t[1], p[2] + T.t[2]}; }
inline M3 transposed(const M3& R) { return {R[0], R[3], R[6], R[1], R[4], R[7], R[2], R[5], R[8]}; }
}  // namespace scanner::mesh
