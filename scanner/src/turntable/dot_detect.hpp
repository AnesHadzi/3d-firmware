#pragma once
#include <vector>
#include "common/image.hpp"
namespace scanner {
struct DotParams {
  double min_contrast = 4;      // counts (10-bit) of the dot above its surroundings, measured on a box-smoothed copy; measured on the rig: a dot gives about 5 at 2 ms and 30 at 10 ms without a lamp
  double min_area_px = 25, max_area_px = 5000;
  double max_elong = 3.0;       // longest / shortest axis of the blob
  int saturated = 1015;         // a blob with a pixel at or above this is rejected (its centroid is pulled)
};
// One white dot found in an image. u, v: pixel coordinates (integer = pixel center, as in OpenCV).
struct DotObs { double u = 0, v = 0, area = 0, contrast = 0, elong = 1; };

// Center of the single blob in the window (center u0,v0, half-width `half` px): background = median of the window
// border, blob = pixels connected to the brightest spot above half its height (its size and shape are judged on these);
// the center is the middle of the outline at a quarter of the height. false when the window is not inside the image, the contrast is too low, the blob touches the
// window border (cut off), is saturated, or its size or shape is not a dot. About 1/50 px on a clean dot.
bool refine_blob(const Image16& img, double u0, double v0, int half, const DotParams& p, DotObs& out);

// All dots in the whole image (acquisition, once per scan or after the dots were lost): finds bright spots on a
// quarter-size copy against their local surroundings, then refines each at full size.
std::vector<DotObs> detect_all(const Image16& img, const DotParams& p);
}  // namespace scanner
