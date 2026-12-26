#include "laser/peaks.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
// Faithful per-line port of oak4dpr laserline.find_peaks (vectorized numpy -> one scalar routine per line).
namespace scanner {
namespace {

constexpr double kInf = INFINITY;

// np.median on a scratch copy (mean of the two middle values for even counts), float32 like numpy.
float median_f32(std::vector<float>& tmp, const float* v, int n) {
  // The values are whole numbers of a 10 or 12 bit sensor: count them instead of partially sorting a copy (the
  // same median, about 3x faster). Anything else (a value outside the table) takes the general way.
  constexpr int kBins = 4096;
  static thread_local std::vector<int> hist(kBins);
  bool whole = true;
  for (int i = 0; i < n; ++i) {
    const float f = v[i];
    if (!(f >= 0 && f < kBins) || f != float(int(f))) { whole = false; break; }
  }
  if (whole) {
    int lo_v = kBins, hi_v = -1;
    for (int i = 0; i < n; ++i) { const int b = int(v[i]); ++hist[size_t(b)]; lo_v = std::min(lo_v, b); hi_v = std::max(hi_v, b); }
    const int mid = n / 2;   // 0-based index of the upper middle value
    int cum = 0, upper = hi_v, lower = hi_v;
    bool have_lower = false;
    for (int b = lo_v; b <= hi_v; ++b) {
      const int c = hist[size_t(b)];
      if (!have_lower && n % 2 == 0 && cum + c >= mid) { lower = b; have_lower = true; }   // element mid-1
      if (cum + c > mid) { upper = b; break; }
      cum += c;
    }
    std::fill(hist.begin() + lo_v, hist.begin() + hi_v + 1, 0);
    if (n % 2) return float(upper);
    return float((double(lower) + double(upper)) * 0.5);
  }
  tmp.assign(v, v + n);
  const int mid = n / 2;
  std::nth_element(tmp.begin(), tmp.begin() + mid, tmp.end());
  float hi = tmp[mid];
  if (n % 2) return hi;
  float lo = *std::max_element(tmp.begin(), tmp.begin() + mid);
  return float((double(lo) + double(hi)) * 0.5);  // numpy mean of float32 pair
}

struct LineOut {
  double pos = NAN, value = 0, fwhm = NAN;
  int width = 0, col = 0;
  Reason reason = Reason::NoLaser;
  uint8_t clipped = 0;
  float median = 0;   // the line's background
};

// im: processed intensities (float32, background removed), raw: raw values (float32), n = line length.
LineOut analyze_line(const float* im, const float* raw, int n, const PeakParams& p, std::vector<float>& tmp) {
  LineOut o;
  // argmax (first max, like numpy)
  int xi = 0;
  for (int i = 1; i < n; ++i) if (im[i] > im[xi]) xi = i;
  const float peak = im[xi];
  const float med = median_f32(tmp, im, n);
  o.col = xi;
  o.median = med;

  const int W = std::max(p.max_run, 0);
  auto val = [&](int off) -> float {  // vals[offs]: zero outside the image
    int c = xi + off;
    return (c >= 0 && c < n) ? im[c] : 0.0f;
  };
  const float halfpk = 0.5f * peak;
  // left/right run lengths: consecutive offsets with vals >= 0.5*peak
  int left = 0, right = 0;
  while (left < W && val(-(left + 1)) >= halfpk) ++left;
  while (right < W && val(right + 1) >= halfpk) ++right;
  const int width = left + right + 1;

  // centroid of the top half, run only (float32 accumulation order is a sum over offsets ascending)
  double s = 0, sw = 0;  // numpy sums float32 pairwise; double here, differences are far below 1e-3
  for (int off = -left; off <= right; ++off) {
    float wt = std::max(val(off) - halfpk, 0.0f);
    s += wt;
    sw += double(wt) * off;
  }
  double x = (s > 0) ? xi + sw / s : (sw == 0 ? NAN : (sw > 0 ? kInf : -kInf));

  // sub-pixel FWHM
  auto vclip = [&](int off) { return val(std::clamp(off, -W, W)); };
  const float lo_in = vclip(-left), lo_out = vclip(-left - 1);
  const float ro_in = vclip(right), ro_out = vclip(right + 1);
  auto frac = [&](float outv, float inv) -> double {
    double f = (double(halfpk) - outv) / (double(inv) - outv);
    if (std::isnan(f)) return NAN;
    return std::clamp(f, 0.0, 1.0);
  };
  const double fl = frac(lo_out, lo_in), fr = frac(ro_out, ro_in);
  double fwhm = (right + 1 - fr) - (-left - 1 + fl);
  if (!std::isfinite(fwhm)) fwhm = double(width);

  // gauss3 / auto
  if (p.method == PeakMethod::Gauss3 || p.method == PeakMethod::Auto) {
    const bool use = (p.method == PeakMethod::Auto) ? fwhm < p.auto_fwhm : true;
    auto g = [&](int c) { return std::max(im[std::clamp(c, 0, n - 1)] - med, 0.5f); };
    const float a = g(xi - 1), b = g(xi), c = g(xi + 1);
    const float la = std::log(a), lb = std::log(b), lc = std::log(c);
    const float den = la - 2 * lb + lc;
    const float dx = 0.5f * (la - lc) / den;
    if (use && den < 0 && std::fabs(dx) <= 1) x = double(xi + dx);
    else if (p.method == PeakMethod::Gauss3) x = double(xi);  // fallback None -> xi + 0
  }

  // saturation: raw values within the run
  bool clipped = false;
  if (p.sat_level > 0) {
    float m = 0;
    for (int off = -left; off <= right; ++off) {
      int c = xi + off;
      if (c >= 0 && c < n) m = std::max(m, raw[c]);
    }
    clipped = m >= float(p.sat_level);
  }

  const bool ok = (peak > p.threshold) && (peak > p.min_contrast * (double(med) + 1)) && (s > 0) && (xi > 2) &&
                  (xi < n - 3);
  Reason reason = ok ? Reason::Ok : Reason::NoLaser;

  // split
  const int outside_d = 2 * std::max(width, 2) + 1;
  float second_near = 0, second_far = 0;
  for (int i = 0; i < n; ++i) {
    int d = std::abs(i - xi);
    if (d > outside_d && d <= p.split_radius) second_near = std::max(second_near, im[i]);
    if (d > p.split_radius) second_far = std::max(second_far, im[i]);
  }
  const bool split = (second_near >= p.second_peak_ratio * peak) || (second_far >= p.far_peak_ratio * peak);

  // lopsided
  int flat_cnt = 0;
  for (int off = -left; off <= right; ++off) if (val(off) >= 0.85f * peak) ++flat_cnt;
  const bool flat_top = flat_cnt > 0.5 * width;
  const double slack = std::max(1.0, p.asym_slack * width);
  bool lopsided = false;
  if (p.max_asymmetry != 0 && std::isfinite(p.max_asymmetry))
    lopsided = (std::max(left, right) > p.max_asymmetry * std::min(left, right) + slack) && !flat_top;

  if (ok && split) reason = Reason::Split;
  if (ok && !split && lopsided) reason = Reason::Lopsided;
  const double thin_lim = std::isnan(p.sat_max_fwhm) ? p.auto_fwhm : p.sat_max_fwhm;
  const bool thin = (p.method == PeakMethod::Gauss3) ? true : fwhm < thin_lim;
  if (ok && clipped && thin) {
    if (p.reject_saturated) reason = Reason::Saturated;
    else x = xi + 0.5 * ((right + 1 - fr) + (-left - 1 + fl));   // the half-height edges do not move when the top is clipped
  }

  o.reason = reason;
  o.clipped = (ok && clipped) ? 1 : 0;
  if (reason == Reason::Ok || (p.keep_doubtful && (reason == Reason::Lopsided || reason == Reason::Split))) {
    o.pos = x; o.value = peak; o.width = width; o.fwhm = fwhm;
  }
  return o;
}

// The line position from its whole profile: v (the part of the line around the brightest pixel, already smoothed over the
// neighboring lines) above background + level * (peak - background). NaN if nothing is there.
double tail_center(const std::vector<float>& v, int near, float background, double level) {
  const int n = int(v.size());
  int xi = near;
  for (int i = std::max(near - 2, 0); i <= std::min(near + 2, n - 1); ++i) if (v[size_t(i)] > v[size_t(xi)]) xi = i;
  const double lvl = background + level * (double(v[size_t(xi)]) - background);
  int l = xi, r = xi;
  while (l > 0 && v[size_t(l - 1)] >= lvl) --l;
  while (r < n - 1 && v[size_t(r + 1)] >= lvl) ++r;
  double s = 0, sx = 0;
  for (int i = l; i <= r; ++i) { const double w = std::max(double(v[size_t(i)]) - lvl, 0.0); s += w; sx += w * i; }
  return s > 0 ? sx / s : NAN;
}

}  // namespace

Peaks find_peaks(const Image16& on, const Image16* off, const PeakParams& p, LineAxis axis, const LaserRoi* roi) {
  if (on.empty()) throw std::invalid_argument("find_peaks: empty image");
  if (off && (off->width != on.width || off->height != on.height))
    throw std::invalid_argument("find_peaks: laser_off size differs from laser_on");
  const int w = on.width, h = on.height;
  const bool rows = axis == LineAxis::Rows;
  const int nlines = rows ? h : w, len = rows ? w : h;
  Peaks out;
  out.axis = axis;
  out.pos.resize(nlines); out.value.resize(nlines); out.width.resize(nlines); out.col.resize(nlines);
  out.fwhm.resize(nlines); out.reason.resize(nlines); out.clipped.resize(nlines);

  // Pass 1, in memory order: brightest pixel of every line. A line whose peak does not exceed the threshold can
  // never be Ok (reason NoLaser, no position), so the full analysis below runs only for the few lines with laser.
  std::vector<float> best(nlines, -1.0f);
  std::vector<int> best_k(nlines, 0);
  auto proc = [&](size_t idx) {
    const float r = float(on.data[idx]);
    return off ? std::max(r - float(off->data[idx]), 0.0f) : r;
  };
  if (roi && (roi->lo.size() != size_t(nlines) || roi->hi.size() != size_t(nlines)))
    throw std::invalid_argument("find_peaks: laser ROI does not match the image");
  // The searched part of line i is [lo(i), hi(i)): the whole line, or what the ROI leaves.
  auto lo_of = [&](int i) { return roi ? std::clamp(roi->lo[size_t(i)], 0, len) : 0; };
  auto hi_of = [&](int i) { return roi ? std::clamp(roi->hi[size_t(i)], 0, len) : len; };
  if (rows) {
    for (int i = 0; i < nlines; ++i) {
      const int hi = hi_of(i);
      for (int k = lo_of(i); k < hi; ++k) {
        const float v = proc(size_t(i) * w + k);
        if (v > best[i]) { best[i] = v; best_k[i] = k; }
      }
    }
  } else if (!roi) {
    for (int k = 0; k < len; ++k)
      for (int i = 0; i < nlines; ++i) {
        const float v = proc(size_t(k) * w + i);
        if (v > best[i]) { best[i] = v; best_k[i] = k; }
      }
  } else {
    for (int i = 0; i < nlines; ++i)
      for (int k = lo_of(i); k < hi_of(i); ++k) {
        const float v = proc(size_t(k) * w + i);
        if (v > best[i]) { best[i] = v; best_k[i] = k; }
      }
  }

  std::vector<float> im(len), raw(len), tmp, around;
  tmp.reserve(len);
  // Weights of the smoothing over neighboring lines.
  const int reach = p.smooth_px > 0 ? int(std::ceil(2.5 * p.smooth_px)) : 0;
  std::vector<float> gauss(size_t(2 * reach + 1), 1.0f);
  for (int d = -reach; reach > 0 && d <= reach; ++d) gauss[size_t(d + reach)] = float(std::exp(-0.5 * d * d / (p.smooth_px * p.smooth_px)));
  float gauss_sum = 0;
  for (float g : gauss) gauss_sum += g;
  for (int i = 0; i < nlines; ++i) {
    if (!(best[i] > p.threshold)) {   // same result as analyze_line gives for such a line
      out.pos[i] = NAN; out.value[i] = 0; out.width[i] = 0; out.col[i] = best_k[i];
      out.fwhm[i] = NAN; out.reason[i] = Reason::NoLaser; out.clipped[i] = 0;
      continue;
    }
    const int lo = lo_of(i), n = hi_of(i) - lo;   // the line is analyzed as if it were only this part
    for (int k = 0; k < n; ++k) {
      const size_t idx = rows ? size_t(i) * w + lo + k : size_t(lo + k) * w + i;
      raw[k] = float(on.data[idx]);
      im[k] = off ? std::max(raw[k] - float(off->data[idx]), 0.0f) : raw[k];
    }
    LineOut o = analyze_line(im.data(), raw.data(), n, p, tmp);
    o.pos += lo; o.col += lo;
    if (p.tail_level > 0 && std::isfinite(o.pos)) {
      const int from = std::max(o.col - p.max_run, 0), to = std::min(o.col + p.max_run + 1, len);
      around.assign(size_t(to - from), 0.0f);
      for (int d = -reach; d <= reach; ++d) {
        const int line = std::clamp(i + d, 0, nlines - 1);
        const float g = gauss[size_t(d + reach)] / gauss_sum;
        for (int k = from; k < to; ++k) around[size_t(k - from)] += g * proc(rows ? size_t(line) * w + k : size_t(k) * w + line);
      }
      const double c = tail_center(around, o.col - from, o.median, p.tail_level);
      if (std::isfinite(c)) o.pos = from + c;
    }
    out.pos[i] = o.pos; out.value[i] = o.value; out.width[i] = o.width; out.col[i] = o.col;
    out.fwhm[i] = o.fwhm; out.reason[i] = o.reason; out.clipped[i] = o.clipped;
  }
  return out;
}
}
