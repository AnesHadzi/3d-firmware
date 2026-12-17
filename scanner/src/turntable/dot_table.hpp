#pragma once
#include <vector>
#include <opencv2/core.hpp>
#include "turntable/rigid.hpp"
namespace scanner {
// One white dot on the turntable's bevel, in the turntable frame (z up the axis, origin on it).
struct TableDot {
  cv::Vec3d X;        // dot center
  cv::Vec3d n;        // unit normal of the surface the dot lies on (the bevel faces outward and up)
  double radius = 2;  // mm
  bool large = false; // index dot
};
struct DotTable { std::vector<TableDot> dots; };
// Nominal CAD numbers of the printed disc (house/quick_concept/artec_style_concept.py): 72 dots every 5 deg on a
// 45 deg bevel at r 87.5, 2.5 mm below the top; 4 larger index dots at 0/90/180/270.
struct TurntableGeometry {
  int n_dots = 72; double ring_radius_mm = 87.5, ring_z_mm = -2.5, dot_radius_mm = 2.0, index_radius_mm = 2.75;
  int index_every = 18; double bevel_deg = 45;   // bevel_deg: elevation of the surface normal above the horizontal
};
DotTable nominal_table(const TurntableGeometry& g);
// Points on the dot's rim (a circle of radius `radius` in the dot's plane): used to predict where the blob's
// centroid lands in the image, which differs from the projected center when the dot is seen at a slant.
void dot_rim(const TableDot& d, int n, std::vector<cv::Vec3d>& out);
}  // namespace scanner
