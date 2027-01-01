#include "profile/profile.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include "geometry/rays.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
namespace {
struct Obs { int line; cv::Point2d px; cv::Vec3d dir; double fwhm; double q; };   // q: share of the weight (1 = full; less for a split, lopsided or dim line)

// All Ok peaks of one camera with their unit directions in that camera's frame.
std::vector<Obs> ok_obs(const CameraModel& cam, const Peaks& pk, double doubtful_weight, double snr_ref, double black) {
  std::vector<Obs> out;
  std::vector<cv::Point2d> px;
  for (size_t i = 0; i < pk.size(); ++i) {
    const bool ok = pk.reason[i] == Reason::Ok;
    if (!ok && !(doubtful_weight > 0 && (pk.reason[i] == Reason::Split || pk.reason[i] == Reason::Lopsided))) continue;
    double x, y;
    peak_pixel(pk, i, x, y);
    if (!std::isfinite(x) || !std::isfinite(y)) continue;
    // A weak line (a dark surface) is located worse: the centroid's error goes with width / peak height, so the weight
    // goes with (peak / snr_ref)^2, capped at 1 for lines at least snr_ref bright.
    const double bright = snr_ref > 0 && pk.value[i] > 0 ? std::min(1.0, ((pk.value[i] + black) / snr_ref) * ((pk.value[i] + black) / snr_ref)) : 1.0;
    out.push_back({int(i), {x, y}, {}, pk.fwhm[i], (ok ? 1.0 : doubtful_weight) * bright});
    px.push_back({x, y});
  }
  const auto dirs = pixel_dirs(cam, px);
  for (size_t k = 0; k < out.size(); ++k) out[k].dir = dirs[k];
  return out;
}

double fw(double f) { return std::isfinite(f) ? std::max(f, 1.0) : 1.0; }
double two_cam_weight(double f0, double f1) {
  const double w = std::max(0.5 * (fw(f0) + fw(f1)), 1.0);
  return 1.0 / (w * w);
}
// Candidates = cam1 peaks within match_radius_px of the epipolar line. Candidates on consecutive lines are one laser
// segment (a dense line always gives several close to the crossing, a missing row or two inside it is bridged); exactly
// one segment is required. Within it the crossing is interpolated between the two peaks that straddle the epipolar line,
// or the nearest peak is used if none straddle. A pair whose rays pass too far apart is a wrong one: dropped.
ProfileResult match_epipolar(const StereoModel& m, const std::vector<Obs>& o0, const std::vector<Obs>& o1, const ProfileConfig& cfg) {
  ProfileResult out;
  ProfileStats& st = out.stats;
  double gap_sum = 0;
  const cv::Matx33d E = skew(m.T) * m.R;
  const double fx1 = m.cam1.K(0, 0);
  std::vector<cv::Vec3d> x1(o1.size());
  for (size_t k = 0; k < o1.size(); ++k) x1[k] = o1[k].dir * (1.0 / o1[k].dir[2]);
  for (const auto& ob : o0) {
    const cv::Vec3d x0 = ob.dir * (1.0 / ob.dir[2]);
    const cv::Vec3d l = E * x0;
    const double ln = std::hypot(l[0], l[1]);
    std::vector<std::pair<size_t, double>> cand;   // (index into o1, signed distance px); o1 is sorted by line
    if (ln > 0)
      for (size_t k = 0; k < o1.size(); ++k) {
        const double d = l.dot(x1[k]) / ln * fx1;
        if (std::abs(d) <= cfg.match_radius_px) cand.push_back({k, d});
      }
    int segments = 0;
    for (size_t c = 0; c < cand.size(); ++c)
      if (c == 0 || o1[cand[c].first].line > o1[cand[c - 1].first].line + 3) ++segments;   // a row or two without a peak (a lopsided line) does not split a stripe
    if (segments != 1) {
      ++st.unmatched;
      ++(segments == 0 ? st.unmatched_none : st.unmatched_multi);
      continue;
    }
    size_t near = 0;
    for (size_t c = 1; c < cand.size(); ++c)
      if (std::abs(cand[c].second) < std::abs(cand[near].second)) near = c;
    cv::Vec3d xm = x1[cand[near].first];
    for (size_t c : {near, near + 1}) {   // straddling pair (c-1, c) with a sign change
      if (c == 0 || c >= cand.size()) continue;
      const double d0 = cand[c - 1].second, d1 = cand[c].second;
      if ((d0 <= 0) == (d1 <= 0) || d0 == d1) continue;
      const double t = d0 / (d0 - d1);
      xm = x1[cand[c - 1].first] + t * (x1[cand[c].first] - x1[cand[c - 1].first]);
      break;
    }
    const auto tr = triangulate_midpoint(cam0_ray(ob.dir), cam1_ray(m, xm));
    if (!tr) { ++st.unmatched; continue; }
    if (tr->gap_mm > cfg.max_gap_mm) { ++st.wide_gap; continue; }
    const Obs& partner = o1[cand[near].first];
    out.points.push_back(ProfilePoint{cv::Vec3f(float(tr->X[0]), float(tr->X[1]), float(tr->X[2])),
                                      float(ob.q * partner.q * two_cam_weight(ob.fwhm, partner.fwhm)), 2, 0, float(ob.px.x), float(ob.px.y)});
    ++st.two_cam;
    gap_sum += tr->gap_mm;
  }
  if (st.two_cam > 0) st.gap_mean_mm = gap_sum / st.two_cam;
  return out;
}

void count_reasons(const Peaks& p, std::array<int, 6>& out) {
  for (Reason r : p.reason) {
    const size_t i = size_t(r);
    if (i < out.size()) ++out[i];
  }
}

std::string num(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s;
  s.precision(9);
  s << v;
  return s.str();
}

std::string reasons_json(const std::array<int, 6>& r) {
  static const char* names[6] = {"Ok", "NoLaser", "Split", "Lopsided", "TooWide", "Saturated"};
  std::string s = "{";
  for (size_t i = 0; i < r.size(); ++i) s += std::string(i ? ", " : "") + "\"" + names[i] + "\": " + std::to_string(r[i]);
  return s + "}";
}
}  // namespace

ProfileResult build_profile(const StereoModel& m, const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg) {
  ProfileResult r = match_epipolar(m, ok_obs(m.cam0, p0, cfg.doubtful_weight, cfg.snr_ref, cfg.snr_black), ok_obs(m.cam1, p1, cfg.doubtful_weight, cfg.snr_ref, cfg.snr_black), cfg);
  count_reasons(p0, r.stats.reasons_cam0);
  count_reasons(p1, r.stats.reasons_cam1);
  return r;
}

int drop_stray(std::vector<ProfilePoint>& line, double radius_mm, int neighbors) {
  if (neighbors <= 0) return 0;
  const float r2 = float(radius_mm * radius_mm);
  std::vector<ProfilePoint> kept;   // decided on the whole line, so a dropped point still counts for its neighbors
  kept.reserve(line.size());
  for (size_t i = 0; i < line.size(); ++i) {
    int near = 0;
    for (size_t k = 0; k < line.size() && near < neighbors; ++k) {
      const cv::Vec3f d = line[k].X - line[i].X;
      if (k != i && d.dot(d) <= r2) ++near;
    }
    if (near >= neighbors) kept.push_back(line[i]);
  }
  const int dropped = int(line.size() - kept.size());
  line = std::move(kept);
  return dropped;
}

int trim_line_ends(std::vector<ProfilePoint>& line, LineAxis axis, int trim, double jump_mm) {
  if (trim <= 0) return 0;
  constexpr float kRowGap = 3;   // a row or two without a point (a weak or dropped peak) does not end a piece
  auto row = [&](size_t i) { return axis == LineAxis::Rows ? line[i].v : line[i].u; };
  std::vector<size_t> order(line.size());
  std::iota(order.begin(), order.end(), size_t(0));
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return row(a) < row(b); });
  std::vector<char> keep(line.size(), 0);
  size_t first = 0;
  for (size_t k = 1; k <= order.size(); ++k) {
    if (k < order.size() && row(order[k]) - row(order[k - 1]) <= kRowGap &&
        cv::norm(line[order[k]].X - line[order[k - 1]].X) <= jump_mm)
      continue;
    for (size_t j = first + size_t(trim); j + size_t(trim) < k; ++j) keep[order[j]] = 1;
    first = k;
  }
  std::vector<ProfilePoint> kept;
  kept.reserve(line.size());
  for (size_t i = 0; i < line.size(); ++i)
    if (keep[i]) kept.push_back(line[i]);
  const int dropped = int(line.size() - kept.size());
  line = std::move(kept);
  return dropped;
}

void merge_stats(ProfileStats& a, const ProfileStats& b) {
  const int n = a.two_cam + b.two_cam;
  if (n > 0) a.gap_mean_mm = (a.gap_mean_mm * a.two_cam + b.gap_mean_mm * b.two_cam) / n;
  for (size_t i = 0; i < a.reasons_cam0.size(); ++i) {
    a.reasons_cam0[i] += b.reasons_cam0[i];
    a.reasons_cam1[i] += b.reasons_cam1[i];
  }
  a.two_cam = n;
  a.wide_gap += b.wide_gap;
  a.stray += b.stray;
  a.off_sheet += b.off_sheet;
  a.trimmed += b.trimmed;
  a.unmatched += b.unmatched;
  a.unmatched_none += b.unmatched_none;
  a.unmatched_multi += b.unmatched_multi;
}

void write_profile_stats(const std::filesystem::path& file, size_t points, const ProfileStats& s, double elapsed_ms, double exposure_us, double gain) {
  std::ofstream f(file, std::ios::trunc);
  if (!f) throw std::runtime_error("cannot write " + file.string());
  f << "{\n"
    << "  \"points\": " << points << ",\n"
    << "  \"two_cam\": " << s.two_cam << ",\n"
    << "  \"wide_gap\": " << s.wide_gap << ",\n"
    << "  \"unmatched\": " << s.unmatched << ",\n"
    << "  \"stray\": " << s.stray << ",\n"
    << "  \"off_sheet\": " << s.off_sheet << ",\n"
    << "  \"trimmed\": " << s.trimmed << ",\n"
    << "  \"unmatched_none\": " << s.unmatched_none << ",\n"
    << "  \"unmatched_multi\": " << s.unmatched_multi << ",\n"
    << "  \"gap_mean_mm\": " << num(s.gap_mean_mm) << ",\n"
    << "  \"reasons_cam0\": " << reasons_json(s.reasons_cam0) << ",\n"
    << "  \"reasons_cam1\": " << reasons_json(s.reasons_cam1) << ",\n"
    << "  \"elapsed_ms\": " << num(elapsed_ms);
  if (gain > 0) f << ",\n  \"exposure_us\": " << num(exposure_us) << ",\n  \"gain\": " << num(gain);
  f << "\n}\n";
  if (!f) throw std::runtime_error("write failed: " + file.string());
}
}  // namespace scanner
