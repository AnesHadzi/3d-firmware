#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include "common/image.hpp"
namespace scanner {
enum class Reason : uint8_t { Ok = 0, NoLaser = 1, Split = 2, Lopsided = 3, TooWide = 4, Saturated = 5 };
enum class PeakMethod { Centroid, Gauss3, Auto, Steger };
// Rows: one peak per image row, searched along x (as laserline.py). Cols: one peak per column, searched along y.
enum class LineAxis { Rows, Cols };
// Defaults = laserline.py find_peaks defaults, intensity thresholds x4 for 10-bit.
struct PeakParams {
  double threshold = 160;           // counts of the raw picture, black level (about 60) and room light included
  // scan: the room light is taken away first (a picture of the station with the laser off, at the scan's exposure), and a line must
  // stand this many counts above it, more where the picture is bright (light_limits), instead of `threshold`. 0: no such picture, `threshold` on the raw one.
  double laser_off_threshold = 20;
  double min_contrast = 2.0; double second_peak_ratio = 0.5; int split_radius = 40;
  double far_peak_ratio = 0.8; double max_asymmetry = 2.0; double asym_slack = 0.15; int max_run = 40;
  PeakMethod method = PeakMethod::Centroid; double auto_fwhm = 4.0;
  int sat_level = 1023;            // <= 0 disables the clipping check
  double sat_max_fwhm = NAN;       // NaN = use auto_fwhm (Python's None)
  bool reject_saturated = false;   // true: a thin line that reaches sat_level is dropped (Saturated); false: kept, its center
                                   // is the middle of the two half-height edges (a clipped top does not move them)
  bool keep_doubtful = false;      // scan: a Split or Lopsided line keeps its position (reason stays Split/Lopsided) for the caller to weigh down; false: no position
  // Where the line is (the checks above are not affected). tail_level > 0: the centroid of everything above background +
  // tail_level * (peak - background), instead of the method above. The line is only about 4 px wide, and its faint sides carry
  // much of the position: on a flat plate the noise of a 3D point fell from 0.092 to 0.054 mm with 0.15 (run1-0278).
  double tail_level = 0.15;
  // Gaussian sigma of a smoothing over neighboring lines before that (0 = none): 0.054 -> 0.036 mm, mixes about 0.15 mm of surface.
  double smooth_px = 0.7;
  // method = Steger: the ridge of the smoothed picture, looked for across the line whatever its slant. Lines without a clear
  // ridge use tail_level and smooth_px.
  double steger_sigma = 3.0;       // sigma along the search direction (across the laser line), pixels: more takes in the light beside the line, which fills valleys
  double steger_along = NAN;       // sigma over the neighboring lines: more rounds the edges that cross the laser line; 0 = none, NaN = the same as steger_sigma
  // method = Steger: every line is measured alone (steger_along and smooth_px are not used), then straight pieces of 2 * line_pieces + 1
  // lines, reaching ahead, centred and behind, are laid over it and mixed by how well each fits. A piece across a step or a corner
  // does not fit and does not count, so the laser's grain goes and the edges stay. 0: off.
  int line_pieces = 0;
  // scan: a peak must be part of a line: this many of the 4 lines before and the 4 after it have their peak in the same place.
  // Glitter and noise, each a bright pixel of its own, are dropped (in camera 1 they also cost the true points they happen to
  // match), and a line whose brightest pixel was one is searched again where its neighbors have the laser. 0: off.
  int line_support = 0;
  double roi_margin_px = 100;       // scan: search the laser on the turntable's disc and this far around it (<= 0: whole line)
};
// Per line, the part of it that is searched: [lo, hi). Empty (hi <= lo): the line has no laser.
struct LaserRoi { std::vector<int> lo, hi; };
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
// limits (light_limits, with laser_off only): a pixel not brighter than this above laser_off is noise: no peak and no second peak.
Peaks find_peaks(const Image16& laser_on, const Image16* laser_off, const PeakParams& p, LineAxis axis, const LaserRoi* roi = nullptr,
                 const Image16* limits = nullptr);
// Pixel coordinate (x, y) of line i's peak.
inline void peak_pixel(const Peaks& pk, size_t i, double& x, double& y) {
  if (pk.axis == LineAxis::Rows) { x = pk.pos[i]; y = double(i); } else { x = double(i); y = pk.pos[i]; }
}
}
