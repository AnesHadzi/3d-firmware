#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include "common/image.hpp"
namespace scanner {
enum class Reason : uint8_t { Ok = 0, NoLaser = 1, Split = 2, Lopsided = 3, TooWide = 4, Saturated = 5 };
enum class PeakMethod { Centroid, Gauss3, Auto };
// Rows: one peak per image row, searched along x (as laserline.py). Cols: one peak per column, searched along y.
enum class LineAxis { Rows, Cols };
// Defaults = laserline.py find_peaks defaults, intensity thresholds x4 for 10-bit.
struct PeakParams {
  double threshold = 160; double min_contrast = 2.0; double second_peak_ratio = 0.5; int split_radius = 40;
  double far_peak_ratio = 0.8; double max_asymmetry = 2.0; double asym_slack = 0.15; int max_run = 40;
  PeakMethod method = PeakMethod::Centroid; double auto_fwhm = 4.0;
  int sat_level = 1023;            // <= 0 disables the clipping check
  double sat_max_fwhm = NAN;       // NaN = use auto_fwhm (Python's None)
};
// One entry per line (row for Rows, column for Cols).
struct Peaks {
  LineAxis axis = LineAxis::Rows;
  std::vector<double> pos;     // sub-pixel position along the search direction, NaN where not Ok
  std::vector<double> value;   // peak height above background, 0 where not Ok
  std::vector<int> width;      // half-maximum run length, 0 where not Ok
  std::vector<int> col;        // integer position of the brightest pixel (all lines)
  std::vector<double> fwhm;    // sub-pixel FWHM, NaN where not Ok
  std::vector<Reason> reason;
  std::vector<uint8_t> clipped; // 1 where the line core reached sat_level (ok & clipped, as Python)
  size_t size() const { return reason.size(); }
};
// laser_on: raw frame. laser_off: background frame or nullptr. Port of oak4dpr laserline.find_peaks.
Peaks find_peaks(const Image16& laser_on, const Image16* laser_off, const PeakParams& p, LineAxis axis);
// Pixel coordinate (x, y) of line i's peak.
inline void peak_pixel(const Peaks& pk, size_t i, double& x, double& y) {
  if (pk.axis == LineAxis::Rows) { x = pk.pos[i]; y = double(i); } else { x = double(i); y = pk.pos[i]; }
}
}
