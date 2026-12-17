#pragma once
#include <cmath>
namespace scanner {
// What the camera model leaves over in the dot pixels: a smooth function of the pixel position (lens distortion and focal
// length are only known from a board seen in part of the image). Learned by the turntable calibration, where every
// dot passes many image positions, and subtracted from every measured dot center. Only orders 2 and 3 of the normalized
// position: constant and linear terms are what a pose change does too, so the fit could not tell them apart.
struct ResidualField {
  static constexpr int N = 7;
  bool valid = false;
  double cx = 728, cy = 544, scale = 1000;   // x = (u - cx) / scale, y = (v - cy) / scale
  double cu[N] = {}, cv[N] = {};
  static void basis(double x, double y, double b[N]) {
    b[0] = x * x; b[1] = x * y; b[2] = y * y; b[3] = x * x * x; b[4] = x * x * y; b[5] = x * y * y; b[6] = y * y * y;
  }
  void eval(double u, double v, double& du, double& dv) const {
    du = dv = 0;
    if (!valid) return;
    double b[N];
    basis((u - cx) / scale, (v - cy) / scale, b);
    for (int k = 0; k < N; ++k) { du += cu[k] * b[k]; dv += cv[k] * b[k]; }
  }
};
}  // namespace scanner
