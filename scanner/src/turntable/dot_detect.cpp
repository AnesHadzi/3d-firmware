#include "turntable/dot_detect.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/imgproc.hpp>
namespace scanner {
namespace {
constexpr double kOutlineLevel = 0.25;   // of the contrast: where the dot's outline is taken for its center
constexpr int kOutlineScale = 6;

// The middle of the dot's outline: the area above kOutlineLevel around the peak (px, py), on an enlarged copy of `roi`
// (cubic), every pixel counting the same. A dot brighter on one side keeps its center, unlike with a brightness-weighted
// centroid. false when the outline leaves the roi (something bright beside the dot).
bool outline_center(const Image16& img, const cv::Rect& roi, int px, int py, double level, double& u, double& v) {
  cv::Mat small(roi.height, roi.width, CV_32F), big;
  for (int y = 0; y < roi.height; ++y)
    for (int x = 0; x < roi.width; ++x) small.at<float>(y, x) = float(img.data[size_t(roi.y + y) * img.width + roi.x + x]);
  cv::resize(small, big, cv::Size(), kOutlineScale, kOutlineScale, cv::INTER_CUBIC);
  cv::Mat labels, stats, centers;
  cv::connectedComponentsWithStats(big >= level, labels, stats, centers);
  const int l = labels.at<int>(int((py - roi.y + 0.5) * kOutlineScale), int((px - roi.x + 0.5) * kOutlineScale));
  if (l == 0) return false;
  const int left = stats.at<int>(l, cv::CC_STAT_LEFT), top = stats.at<int>(l, cv::CC_STAT_TOP);
  if (left == 0 || top == 0 || left + stats.at<int>(l, cv::CC_STAT_WIDTH) == big.cols || top + stats.at<int>(l, cv::CC_STAT_HEIGHT) == big.rows) return false;
  u = roi.x + (centers.at<double>(l, 0) + 0.5) / kOutlineScale - 0.5;   // pixel center = integer
  v = roi.y + (centers.at<double>(l, 1) + 0.5) / kOutlineScale - 0.5;
  return true;
}
}  // namespace

bool refine_blob(const Image16& img, double u0, double v0, int half, const DotParams& p, DotObs& out) {
  const int cx = int(std::lround(u0)), cy = int(std::lround(v0));
  const int x0 = cx - half, x1 = cx + half, y0 = cy - half, y1 = cy + half;
  if (half < 3 || x0 < 1 || y0 < 1 || x1 >= img.width - 1 || y1 >= img.height - 1) return false;
  const int W = x1 - x0 + 1, H = y1 - y0 + 1;
  const int stride = img.width;
  const uint16_t* base = img.data.data();
  thread_local std::vector<uint16_t> border;
  thread_local std::vector<uint8_t> mark;
  thread_local std::vector<int> stack;
  thread_local std::vector<int32_t> tmp, sm;   // box-smoothed window (sum over k x k)
  border.clear();
  for (int x = x0; x <= x1; ++x) { border.push_back(base[size_t(y0) * stride + x]); border.push_back(base[size_t(y1) * stride + x]); }
  for (int y = y0 + 1; y < y1; ++y) { border.push_back(base[size_t(y) * stride + x0]); border.push_back(base[size_t(y) * stride + x1]); }
  std::nth_element(border.begin(), border.begin() + border.size() / 2, border.end());
  const double bg = border[border.size() / 2];

  // A dim dot (a few counts over the background, in noise of a few counts) is found on a box-smoothed copy of the
  // window: the box is about a third of the dot, so the noise falls by about the box side and the dot stays.
  const int k = std::clamp((half / 6) | 1, 3, 9), kr = k / 2, kk = k * k;
  tmp.assign(size_t(W) * H, 0);
  sm.assign(size_t(W) * H, 0);
  for (int y = 0; y < H; ++y) {   // horizontal sums
    const uint16_t* row = base + size_t(y0 + y) * stride + x0;
    int32_t acc = 0;
    for (int x = 0; x < k && x < W; ++x) acc += row[x];
    for (int x = kr; x < W - kr; ++x) {
      tmp[size_t(y) * W + x] = acc;
      if (x + kr + 1 < W) acc += row[x + kr + 1] - row[x - kr];
    }
  }
  for (int x = kr; x < W - kr; ++x) {   // vertical sums
    int32_t acc = 0;
    for (int y = 0; y < k && y < H; ++y) acc += tmp[size_t(y) * W + x];
    for (int y = kr; y < H - kr; ++y) {
      sm[size_t(y) * W + x] = acc;
      if (y + kr + 1 < H) acc += tmp[size_t(y + kr + 1) * W + x] - tmp[size_t(y - kr) * W + x];
    }
  }
  int32_t best = -1; int bx = 0, by = 0;
  for (int y = kr + 1; y < H - kr - 1; ++y)
    for (int x = kr + 1; x < W - kr - 1; ++x) { const int32_t v = sm[size_t(y) * W + x]; if (v > best) { best = v; bx = x; by = y; } }
  if (best < 0) return false;
  const double contrast = double(best) / kk - bg;
  if (contrast < p.min_contrast) return false;
  const double thr_sum = (bg + 0.5 * contrast) * kk;   // the half-height level, on the smoothed sums

  mark.assign(size_t(W) * H, 0);
  stack.clear();
  auto push = [&](int x, int y) {
    uint8_t& m = mark[size_t(y) * W + x];
    if (m) return;
    m = 1;
    if (x >= kr && x < W - kr && y >= kr && y < H - kr && double(sm[size_t(y) * W + x]) >= thr_sum) stack.push_back(y * W + x);
  };
  push(bx, by);
  double sw = 0, swx = 0, swy = 0, sxx = 0, syy = 0, sxy = 0;
  int area = 0;
  int xa = bx, xb = bx, ya = by, yb = by;   // the blob's bounding box
  while (!stack.empty()) {
    const int idx = stack.back();
    stack.pop_back();
    const int y = idx / W, x = idx - y * W;
    if (x <= kr + 1 || x >= W - kr - 2 || y <= kr + 1 || y >= H - kr - 2) return false;   // blob runs out of the window
    const double v = base[size_t(y0 + y) * stride + x0 + x];
    if (v >= p.saturated) return false;
    const double w = v - bg;   // raw weights: smoothing only decides which pixels belong to the dot
    sw += w; swx += w * x; swy += w * y; sxx += w * x * x; syy += w * y * y; sxy += w * x * y;
    ++area;
    xa = std::min(xa, x); xb = std::max(xb, x); ya = std::min(ya, y); yb = std::max(yb, y);
    push(x + 1, y); push(x - 1, y); push(x, y + 1); push(x, y - 1);
  }
  if (area < p.min_area_px || area > p.max_area_px || sw <= 0) return false;
  const double mx = swx / sw, my = swy / sw;
  const double cxx = sxx / sw - mx * mx, cyy = syy / sw - my * my, cxy = sxy / sw - mx * my;
  const double tr = cxx + cyy, det = cxx * cyy - cxy * cxy;
  const double disc = std::sqrt(std::max(0.0, tr * tr / 4 - det));
  const double l1 = tr / 2 + disc, l2 = std::max(tr / 2 - disc, 1e-6);
  const double elong = std::sqrt(l1 / l2);
  if (elong > p.max_elong) return false;
  // Size and shape are judged at half height (above); the center comes from the lower outline, or from the weighted
  // centroid when that outline runs into something else.
  double u = x0 + mx, v = y0 + my;
  const int margin = std::max(6, std::max(xb - xa, yb - ya) / 2);
  const cv::Rect roi = cv::Rect(x0 + xa - margin, y0 + ya - margin, xb - xa + 1 + 2 * margin, yb - ya + 1 + 2 * margin) & cv::Rect(x0, y0, W, H);
  double ou, ov;
  if (outline_center(img, roi, x0 + bx, y0 + by, bg + kOutlineLevel * contrast, ou, ov)) { u = ou; v = ov; }
  out = DotObs{u, v, double(area), contrast, elong};
  return true;
}

std::vector<DotObs> detect_all(const Image16& img, const DotParams& p) {
  constexpr int S = 4;
  const int sw = img.width / S, sh = img.height / S;
  std::vector<DotObs> res;
  if (sw < 40 || sh < 40) return res;
  std::vector<uint16_t> small(size_t(sw) * sh);
  for (int y = 0; y < sh; ++y) {
    uint32_t acc[512];   // sw <= 512 for the sensors used (1456 / 4 = 364)
    const int n = std::min(sw, 512);
    for (int x = 0; x < n; ++x) acc[x] = 0;
    for (int k = 0; k < S; ++k) {
      const uint16_t* row = img.data.data() + size_t(y * S + k) * img.width;
      for (int x = 0; x < n; ++x) acc[x] += uint32_t(row[x * S]) + row[x * S + 1] + row[x * S + 2] + row[x * S + 3];
    }
    for (int x = 0; x < n; ++x) small[size_t(y) * sw + x] = uint16_t(acc[x] / (S * S));
  }
  // Local mean (box, radius R small px) by an integral image: the surroundings of each pixel.
  constexpr int R = 14;
  std::vector<uint32_t> ii(size_t(sw + 1) * (sh + 1), 0);
  for (int y = 0; y < sh; ++y) {
    uint32_t run = 0;
    for (int x = 0; x < sw; ++x) {
      run += small[size_t(y) * sw + x];
      ii[size_t(y + 1) * (sw + 1) + x + 1] = ii[size_t(y) * (sw + 1) + x + 1] + run;
    }
  }
  auto box_mean = [&](int x, int y) {
    const int xa = std::max(0, x - R), xb = std::min(sw, x + R + 1), ya = std::max(0, y - R), yb = std::min(sh, y + R + 1);
    const uint32_t s = ii[size_t(yb) * (sw + 1) + xb] - ii[size_t(ya) * (sw + 1) + xb] - ii[size_t(yb) * (sw + 1) + xa] + ii[size_t(ya) * (sw + 1) + xa];
    return double(s) / double((xb - xa) * (yb - ya));
  };
  const double dthr = 0.5 * p.min_contrast;
  std::vector<uint8_t> cand(size_t(sw) * sh, 0);
  for (int y = 0; y < sh; ++y)
    for (int x = 0; x < sw; ++x) cand[size_t(y) * sw + x] = small[size_t(y) * sw + x] > box_mean(x, y) + dthr;
  std::vector<int> stack;
  for (int y0 = 0; y0 < sh; ++y0)
    for (int x0 = 0; x0 < sw; ++x0) {
      if (cand[size_t(y0) * sw + x0] != 1) continue;
      stack.assign(1, y0 * sw + x0);
      cand[size_t(y0) * sw + x0] = 2;
      double a = 0, sx = 0, sy = 0;
      while (!stack.empty()) {
        const int idx = stack.back();
        stack.pop_back();
        const int y = idx / sw, x = idx - y * sw;
        a += 1; sx += x; sy += y;
        const int nb[4][2] = {{x + 1, y}, {x - 1, y}, {x, y + 1}, {x, y - 1}};
        for (const auto& q : nb)
          if (q[0] >= 0 && q[1] >= 0 && q[0] < sw && q[1] < sh && cand[size_t(q[1]) * sw + q[0]] == 1) {
            cand[size_t(q[1]) * sw + q[0]] = 2;
            stack.push_back(q[1] * sw + q[0]);
          }
      }
      if (a < 3 || a > 900) continue;   // a dot is 3..400 quarter-size pixels; larger is a lamp, a wall or the object
      const double u = (sx / a) * S + (S - 1) / 2.0, v = (sy / a) * S + (S - 1) / 2.0;
      const int half = int(std::sqrt(a / 3.14159265358979) * S * 1.3) + 10;
      DotObs o;
      if (refine_blob(img, u, v, half, p, o)) res.push_back(o);
    }
  return res;
}
}  // namespace scanner
