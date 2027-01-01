#include "laser/peaks.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
// Faithful per-line port of oak4dpr laserline.find_peaks (vectorized numpy -> one scalar routine per line).
namespace scanner {
namespace {

constexpr double kInf = INFINITY;

// Loops over one picture line, written so that the compiler uses vector instructions (this file is built with -O3).
uint16_t max_of(const uint16_t* v, int n) {
  uint16_t m = 0;
  for (int i = 0; i < n; ++i) m = std::max(m, v[i]);
  return m;
}
int count_below(const uint16_t* v, int n, int limit) {   // how many values are < limit; limit 0..65535, n < 65536
  const uint16_t lim = uint16_t(limit);
  uint16_t c = 0;
  for (int i = 0; i < n; ++i) c = uint16_t(c + (v[i] < lim));
  return c;
}

// The value with `rank` values before it in sorted order. Starts at `guess` (the background hardly changes from line to line, so
// two or three passes over the line are enough).
int ranked(const uint16_t* v, int n, int rank, int guess) {
  int lo = 0, hi = 65535;   // the answer is in lo..hi
  for (int m = std::clamp(guess, lo, hi), step = 1;; step *= 2) {
    if (m > 0 && count_below(v, n, m) > rank) { hi = m - 1; if (lo == hi) return lo; m = std::max(lo, m - step); }
    else if (m == 65535 || count_below(v, n, m + 1) > rank) return m;
    else { lo = m + 1; if (lo == hi) return lo; m = std::min(hi, m + step); }
    if (step > 64) { m = lo + (hi - lo) / 2; }
  }
}
// np.median: the mean of the two middle values for even counts.
float median_of(const uint16_t* v, int n, int& guess) {
  const int upper = guess = ranked(v, n, n / 2, guess);
  if (n % 2) return float(upper);
  const int lower = count_below(v, n, upper) <= n / 2 - 1 ? upper : ranked(v, n, n / 2 - 1, upper - 1);
  return float((double(lower) + double(upper)) * 0.5);
}

struct LineOut {
  double pos = NAN, value = 0, fwhm = NAN;
  int width = 0, col = 0;
  Reason reason = Reason::NoLaser;
  uint8_t clipped = 0;
  float median = 0;   // the line's background
};

// im: processed intensities (background removed), seen: the same with 0 where it is only noise, raw: raw values, n = line length, xi: the first brightest pixel of seen,
// guess: about the median of the line (updated).
LineOut analyze_line(const uint16_t* im, const uint16_t* seen, const uint16_t* raw, int n, int xi, const PeakParams& p, int& guess) {
  LineOut o;
  const float peak = im[xi];
  const float med = median_of(im, n, guess);
  o.col = xi;
  o.median = med;

  const int W = std::max(p.max_run, 0);
  auto val = [&](int off) -> float {  // vals[offs]: zero outside the image
    int c = xi + off;
    return (c >= 0 && c < n) ? float(im[c]) : 0.0f;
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
    auto g = [&](int c) { return std::max(float(im[std::clamp(c, 0, n - 1)]) - med, 0.5f); };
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
      if (c >= 0 && c < n) m = std::max(m, float(raw[c]));
    }
    clipped = m >= float(p.sat_level);
  }

  const bool ok = (peak > p.threshold) && (peak > p.min_contrast * (double(med) + 1)) && (s > 0) && (xi > 2) &&
                  (xi < n - 3);
  Reason reason = ok ? Reason::Ok : Reason::NoLaser;

  // split
  const int outside_d = 2 * std::max(width, 2) + 1;
  // brightest pixel at a distance d from xi: outside_d < d <= split_radius (near), d > split_radius (far)
  auto max_in = [&](int from, int to) { from = std::max(from, 0); to = std::min(to, n); return to > from ? float(max_of(seen + from, to - from)) : 0.0f; };
  const int sr = p.split_radius, far_from = std::max(sr, -1) + 1;
  const float second_near = std::max(max_in(xi - sr, xi - outside_d), max_in(xi + outside_d + 1, xi + sr + 1));
  const float second_far = std::max(max_in(0, xi - far_from + 1), max_in(xi + far_from, n));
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

// The ridge of the picture around line i, position k0 (Steger 1998): in the smoothed picture the direction of strongest downward
// curvature runs across the laser line, and the first derivative along it is zero on the ridge. The point found lies a little off the
// line i for a slanted laser line, so it is followed along the ridge back to line i. NaN: no clear ridge here.
struct RidgeKernels {
  int reach; std::vector<double> g, d, dd;   // Gaussian, first and second derivative
  explicit RidgeKernels(double sigma) : reach(int(std::ceil(3 * sigma))) {
    if (sigma <= 0) { g = {1}; d = dd = {0}; return; }   // no smoothing: only the line itself
    const double s2 = sigma * sigma;
    double sum = 0, dd_sum = 0;
    for (int o = -reach; o <= reach; ++o) { g.push_back(std::exp(-0.5 * o * o / s2)); sum += g.back(); }
    for (int o = -reach; o <= reach; ++o) {
      double& v = g[size_t(o + reach)];
      v /= sum;
      d.push_back(v * o / s2); dd.push_back(v * (o * o / s2 - 1) / s2);
      dd_sum += dd.back();
    }
    for (double& v : dd) v -= dd_sum / double(dd.size());   // a constant background has no curvature
  }
};
template <class Get>   // get(line, k): picture value; kr: across the laser line (along k), ka: over the lines
double ridge_center(const Get& get, const RidgeKernels& kr, const RidgeKernels& ka, int i, int k0, int nlines, int len, std::vector<double>& buf) {
  constexpr int kSearch = 5;   // the ridge is within this many pixels of the half-height centroid
  constexpr double kMaxStep = 1.5, kMinAcross = 0.2;   // pixels from the pixel to the ridge; a line nearly along the search direction has no position
  const int r = kr.reach, from = k0 - kSearch - r, n = 2 * (kSearch + r) + 1;
  buf.assign(size_t(3 * n), 0.0);
  double *a0 = buf.data(), *a1 = a0 + n, *a2 = a1 + n;   // smoothed, first, second derivative over the lines
  for (int o = -ka.reach; o <= ka.reach; ++o) {
    const int line = std::clamp(i + o, 0, nlines - 1);
    const size_t w = size_t(o + ka.reach);
    const double g = ka.g[w], d = ka.d[w], dd = ka.dd[w];
    for (int k = 0; k < n; ++k) {
      const double v = get(line, std::clamp(from + k, 0, len - 1));
      a0[k] += g * v; a1[k] += d * v; a2[k] += dd * v;
    }
  }
  double best = 0, kx = 0, kxx = 0, ky = 0, kyy = 0, kxy = 0;
  int at = -1;
  for (int c = 0; c <= 2 * kSearch; ++c) {
    double x = 0, xx = 0, y = 0, yy = 0, xy = 0;
    for (int o = 0; o <= 2 * r; ++o) {
      const size_t s = size_t(o);
      x += kr.d[s] * a0[c + o]; xx += kr.dd[s] * a0[c + o];
      y += kr.g[s] * a1[c + o]; yy += kr.g[s] * a2[c + o]; xy += kr.d[s] * a1[c + o];
    }
    if (xx + yy < best) { best = xx + yy; at = c; kx = x; kxx = xx; ky = y; kyy = yy; kxy = xy; }
  }
  if (at < 0) return NAN;
  const double ev = 0.5 * (kxx + kyy) - std::sqrt(0.25 * (kxx - kyy) * (kxx - kyy) + kxy * kxy);   // strongest downward curvature
  double nx = ev - kyy, ny = kxy;   // its direction
  if (std::hypot(nx, ny) < 1e-12) { nx = kxy; ny = ev - kxx; }
  const double l = std::hypot(nx, ny);
  if (!(ev < 0) || l < 1e-12) return NAN;
  nx /= l; ny /= l;
  const double t = -(kx * nx + ky * ny) / ev;
  if (std::fabs(nx) < kMinAcross || std::fabs(t) > kMaxStep) return NAN;
  return k0 - kSearch + at + t / nx;
}

// PeakParams::line_pieces: straight pieces of 2h+1 lines laid over line i (ahead, centred, behind), mixed by how well each fits.
void mix_pieces(std::vector<double>& pos, int h) {
  const std::vector<double> x = pos;
  const int n = int(x.size());
  // The grain of this picture: how far a line is from the middle of its two neighbors, typically (edges are rare, the median leaves them out).
  constexpr double kUsualNoise = 0.12, kMinNoise = 0.05, kMaxNoise = 0.4;   // pixels
  double noise = kUsualNoise;
  std::vector<double> off;
  for (int i = 1; i + 1 < n; ++i) {
    const double d = x[size_t(i)] - 0.5 * (x[size_t(i - 1)] + x[size_t(i + 1)]);
    if (std::isfinite(d)) off.push_back(std::fabs(d));
  }
  if (off.size() > 50) {
    const auto mid = off.begin() + long(off.size() / 2);
    std::nth_element(off.begin(), mid, off.end());
    noise = std::clamp(1.4826 * *mid / std::sqrt(1.5), kMinNoise, kMaxNoise);
  }
  struct Piece { double at, misfit, trust; };
  std::vector<Piece> pieces;
  for (int i = 0; i < n; ++i) {
    if (!std::isfinite(x[size_t(i)])) continue;
    pieces.clear();
    double best = kInf;
    for (int c = i - h; c <= i + h; ++c) {
      double k = 0, s = 0, ss = 0, sy = 0, sxy = 0, syy = 0;
      for (int j = std::max(c - h, 0); j <= std::min(c + h, n - 1); ++j) {
        if (!std::isfinite(x[size_t(j)])) continue;
        const double d = j - i, y = x[size_t(j)] - x[size_t(i)];
        k += 1; s += d; ss += d * d; sy += y; sxy += d * y; syy += y * y;
      }
      if (k < h + 1) continue;   // too few lines with the laser
      const double den = k * ss - s * s, slope = (k * sxy - s * sy) / den, at = (sy - slope * s) / k;
      // a missing line counts like one that fits as well as the grain lets it
      const double misfit = std::max(syy - at * sy - slope * sxy, 0.0) / (noise * noise) + (2 * h + 1 - k);
      pieces.push_back({at, misfit, den / ss});   // den / ss: 1 / variance of `at`, an end of a piece is less sure than its middle
      best = std::min(best, misfit);
    }
    double w = 0, sum = 0;
    for (const Piece& p : pieces) { const double g = p.trust * std::exp(-0.5 * (p.misfit - best)); w += g; sum += g * p.at; }
    if (w > 0) pos[size_t(i)] = x[size_t(i)] + sum / w;
  }
}

}  // namespace

Peaks find_peaks(const Image16& on, const Image16* off, const PeakParams& p, LineAxis axis, const LaserRoi* roi, const Image16* limits) {
  if (on.empty()) throw std::invalid_argument("find_peaks: empty image");
  if (off && (off->width != on.width || off->height != on.height))
    throw std::invalid_argument("find_peaks: laser_off size differs from laser_on");
  if (limits && (!off || limits->data.size() != on.data.size())) throw std::invalid_argument("find_peaks: limits need a laser_off of the same size");
  const int w = on.width, h = on.height;
  const bool rows = axis == LineAxis::Rows;
  const int nlines = rows ? h : w, len = rows ? w : h;
  Peaks out;
  out.axis = axis;
  out.pos.resize(nlines); out.value.resize(nlines); out.width.resize(nlines); out.col.resize(nlines);
  out.fwhm.resize(nlines); out.reason.resize(nlines); out.clipped.resize(nlines);

  // The picture without the room light, made once per frame (each camera has its own thread, and with it its own buffer).
  static thread_local std::vector<uint16_t> without, above;
  if (off) {
    without.resize(on.data.size());
    const uint16_t *a = on.data.data(), *b = off->data.data();
    uint16_t* d = without.data();
    for (size_t k = 0, all = on.data.size(); k < all; ++k) d[k] = a[k] > b[k] ? uint16_t(a[k] - b[k]) : uint16_t(0);
  }
  const uint16_t* const lit = off ? without.data() : on.data.data();
  if (limits) {
    above.resize(on.data.size());
    const uint16_t *a = without.data(), *l = limits->data.data();
    uint16_t* d = above.data();
    for (size_t k = 0, all = on.data.size(); k < all; ++k) d[k] = a[k] > l[k] ? a[k] : uint16_t(0);
  }
  const uint16_t* const clear = limits ? above.data() : lit;
  auto proc = [&](size_t idx) { return lit[idx]; };
  if (roi && (roi->lo.size() != size_t(nlines) || roi->hi.size() != size_t(nlines)))
    throw std::invalid_argument("find_peaks: laser ROI does not match the image");
  // The searched part of line i is [lo(i), hi(i)): the whole line, or what the ROI leaves.
  auto lo_of = [&](int i) { return roi ? std::clamp(roi->lo[size_t(i)], 0, len) : 0; };
  auto hi_of = [&](int i) { return roi ? std::clamp(roi->hi[size_t(i)], 0, len) : len; };
  std::vector<uint16_t> im_buf(len), seen_buf(len), raw_buf(len);
  std::vector<float> around;
  int guess = off ? 0 : 64;   // the background of the line before
  // Weights of the smoothing over neighboring lines.
  const bool by_pieces = p.method == PeakMethod::Steger && p.line_pieces > 0;   // no smoothing over the lines: mix_pieces does it
  const int reach = p.smooth_px > 0 && !by_pieces ? int(std::ceil(2.5 * p.smooth_px)) : 0;
  std::vector<float> gauss(size_t(2 * reach + 1), 1.0f);
  for (int d = -reach; reach > 0 && d <= reach; ++d) gauss[size_t(d + reach)] = float(std::exp(-0.5 * d * d / (p.smooth_px * p.smooth_px)));
  float gauss_sum = 0;
  for (float g : gauss) gauss_sum += g;
  const bool steger = p.method == PeakMethod::Steger;
  const RidgeKernels ridge(steger ? p.steger_sigma : 1.0), over(by_pieces ? 0.0 : steger ? (std::isnan(p.steger_along) ? p.steger_sigma : p.steger_along) : 1.0);
  std::vector<double> buf;
  auto value = [&](int line, int k) { return double(proc(rows ? size_t(line) * w + k : size_t(k) * w + line)); };
  auto search = [&](int i, int lo, int hi) {
    const int n = hi - lo;   // the line is analyzed as if it were only this part
    auto no_laser = [&](int col) {   // same result as analyze_line gives for a line that does not exceed the threshold
      out.pos[i] = NAN; out.value[i] = 0; out.width[i] = 0; out.col[i] = col;
      out.fwhm[i] = NAN; out.reason[i] = Reason::NoLaser; out.clipped[i] = 0;
    };
    if (n <= 0) { no_laser(0); return; }
    const uint16_t *im = im_buf.data(), *seen = seen_buf.data(), *raw = raw_buf.data();
    if (rows) { im = lit + size_t(i) * w + lo; seen = clear + size_t(i) * w + lo; raw = on.data.data() + size_t(i) * w + lo; }
    else
      for (int k = 0; k < n; ++k) {
        const size_t idx = size_t(lo + k) * w + i;
        raw_buf[size_t(k)] = on.data[idx]; im_buf[size_t(k)] = proc(idx); seen_buf[size_t(k)] = clear[idx];
      }
    const uint16_t peak = max_of(seen, n);
    const int xi = int(std::find(seen, seen + n, peak) - seen);
    if (!(peak > p.threshold)) { no_laser(lo + xi); return; }
    LineOut o = analyze_line(im, seen, raw, n, xi, p, guess);
    o.pos += lo; o.col += lo;
    double on_ridge = NAN;
    if (steger && std::isfinite(o.pos)) on_ridge = ridge_center(value, ridge, over, i, int(std::lround(o.pos)), nlines, len, buf);
    if (std::isfinite(on_ridge)) o.pos = on_ridge;
    else if (p.tail_level > 0 && std::isfinite(o.pos)) {   // also for Steger where the ridge is not clear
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
  };
  for (int i = 0; i < nlines; ++i) search(i, lo_of(i), hi_of(i));
  if (p.line_support <= 0) { if (by_pieces) mix_pieces(out.pos, p.line_pieces); return out; }

  constexpr int kBeside = 4, kSearchAgainPx = 10;
  constexpr double kPerLinePx = 1.5, kPlayPx = 1;   // how far the laser may step aside from one line to the next, and its noise
  auto near = [&](int i, int j, double x) { return std::isfinite(out.pos[j]) && std::fabs(out.pos[j] - x) <= kPerLinePx * std::abs(j - i) + kPlayPx; };
  auto stands_alone = [&](int i) {
    int n = 0;
    for (int j = std::max(i - kBeside, 0); j <= std::min(i + kBeside, nlines - 1); ++j) n += j != i && near(i, j, out.pos[i]);
    return n < p.line_support;
  };
  auto drop_alone = [&] {
    std::vector<int> alone;
    for (int i = 0; i < nlines; ++i) if (std::isfinite(out.pos[i]) && stands_alone(i)) alone.push_back(i);
    for (int i : alone) { out.pos[i] = NAN; out.value[i] = 0; out.width[i] = 0; out.fwhm[i] = NAN; out.reason[i] = Reason::NoLaser; out.clipped[i] = 0; }
  };
  drop_alone();
  // Between two lines with the laser that agree: there it is, if anywhere.
  for (int a = -1, i = 0; i < nlines; ++i) {
    if (!std::isfinite(out.pos[i])) continue;
    if (a >= 0 && i - a > 1 && i - a <= 2 * kBeside && near(a, i, out.pos[a]))
      for (int k = a + 1; k < i; ++k) {
        const int x = int(std::lround(out.pos[a] + (out.pos[i] - out.pos[a]) * (k - a) / (i - a)));
        search(k, std::max(lo_of(k), x - kSearchAgainPx), std::min(hi_of(k), x + kSearchAgainPx + 1));
      }
    a = i;
  }
  drop_alone();
  if (by_pieces) mix_pieces(out.pos, p.line_pieces);
  return out;
}
}
