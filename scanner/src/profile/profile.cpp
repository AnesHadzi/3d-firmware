#include "profile/profile.hpp"
#include <numeric>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
namespace scanner {
namespace {
constexpr double kOneCamFactor = 1.96;   // 1.4^2: one-camera weight relative to a two-camera point

struct Obs { int line; cv::Point2d px; cv::Vec3d dir; double fwhm; double q; };   // q: quality share of the weight (1 = full)   // q: 1, or the doubtful weight for a split/lopsided line

// All Ok peaks of one camera with their unit directions in that camera's frame.
std::vector<Obs> ok_obs(const CameraModel& cam, const Peaks& pk, double doubtful_weight, double snr_ref) {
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
    const double bright = snr_ref > 0 && pk.value[i] > 0 ? std::min(1.0, (pk.value[i] / snr_ref) * (pk.value[i] / snr_ref)) : 1.0;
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
// A one-camera point is the camera ray cut with the laser plane. Where the ray meets the plane at a shallow angle
// (sin of the angle, s) a pixel of error moves the point by 1/s pixels' worth along the line, so such points count less.
double one_cam_weight(double f, double s = 1.0) {
  const double k = std::min(1.0, (s / 0.3) * (s / 0.3));
  return k / (fw(f) * fw(f)) / kOneCamFactor;
}

ProfilePoint make_point(const cv::Vec3d& X, double w, uint8_t src, const cv::Point2d& px) {
  return ProfilePoint{cv::Vec3f(float(X[0]), float(X[1]), float(X[2])), float(w), src, 0, float(px.x), float(px.y)};
}

// Line coordinate (index direction) and position along the search direction of pixel q for a peak axis.
double line_coord(LineAxis a, const cv::Point2d& q) { return a == LineAxis::Rows ? q.y : q.x; }

cv::Matx33d skew(const cv::Vec3d& t) { return {0, -t[2], t[1], t[2], 0, -t[0], -t[1], t[0], 0}; }

struct Acc {
  ProfileResult r;
  double drift_sum = 0, gap_sum = 0;
};

void add_two_cam(Acc& a, const Triangulated& tr, const Obs& o0, double f1, double q1, const std::optional<Plane>& plane) {
  a.r.points.push_back(make_point(tr.X, o0.q * q1 * two_cam_weight(o0.fwhm, f1), 2, o0.px));
  ++a.r.stats.two_cam;
  a.gap_sum += tr.gap_mm;
  if (plane) a.drift_sum += signed_distance(*plane, tr.X);
}

// Pairing by the epipolar geometry, which does not depend on the laser plane (a plane that is a few tenths of a mm
// off moved the predicted partner by several pixels). Candidates = cam1 peaks within match_radius_px of the epipolar
// line. Candidates on consecutive lines are one laser segment (a dense line always gives several close to the
// crossing, a missing row or two inside it is bridged); exactly one segment is required. Within it the crossing is interpolated between the two peaks that
// straddle the epipolar line, or the nearest peak is used if none straddle.
// With a plane: the pair's distance from it is recorded; a pair further than the tolerance (a reflection, a second
// bounce in a hole) is dropped, any other is moved onto the plane (the laser lies in it, so what is off it is error).
// A peak with no partner (hidden from the other camera) becomes a one-camera point: its ray cut with the plane.
void match_epipolar(Acc& a, const StereoModel& m, const std::optional<Plane>& plane, const std::vector<Obs>& o0,
                    const std::vector<Obs>& o1, const ProfileConfig& cfg) {
  const cv::Matx33d E = skew(m.T) * m.R;
  const double fx1 = m.cam1.K(0, 0);
  std::vector<cv::Vec3d> x1(o1.size());
  for (size_t k = 0; k < o1.size(); ++k) x1[k] = o1[k].dir * (1.0 / o1[k].dir[2]);
  std::vector<char> used(o1.size(), 0);
  const double reject_mm = plane ? std::max(cfg.plane_reject_sigma * std::max(plane->rms_mm, 0.01), cfg.plane_reject_mm) : 0.0;
  auto angle_bin = [](double s) { return s < 0.15 ? 0 : s < 0.25 ? 1 : s < 0.35 ? 2 : 3; };
  for (const auto& ob : o0) {
    const Ray r0 = cam0_ray(ob.dir);
    auto one_cam0 = [&] {
      if (!plane) return;
      const auto hit = intersect(r0, *plane);
      if (!hit) return;
      a.r.points.push_back(make_point(*hit, ob.q * one_cam_weight(ob.fwhm, std::abs(plane->n.dot(r0.d))), 0, ob.px));
      ++a.r.stats.one_cam0;
    };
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
      ++a.r.stats.unmatched;
      ++(segments == 0 ? a.r.stats.unmatched_none : a.r.stats.unmatched_multi);
      if (segments == 0) one_cam0();   // not seen by the other camera; with several segments it is not known which is the partner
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
    const Ray r1 = cam1_ray(m, xm);
    auto tr = triangulate_midpoint(r0, r1);
    if (!tr) { ++a.r.stats.unmatched; one_cam0(); continue; }
    for (const auto& c : cand) used[c.first] = 1;
    if (plane) {
      const double d = signed_distance(*plane, tr->X);
      const int db = std::clamp(int(std::floor((d + 0.5125) / 0.025)), 0, ProfileStats::kDistBins - 1);
      ++a.r.stats.dist_cam0[size_t(angle_bin(std::abs(plane->n.dot(r0.d))))][size_t(db)];
      ++a.r.stats.dist_cam1[size_t(angle_bin(std::abs(plane->n.dot(r1.d))))][size_t(db)];
      if (std::abs(d) > 3 * reject_mm) { ++a.r.stats.rejected_plane; continue; }   // a reflection: dropped; a pair a little off the plane counts less the further it is
      a.drift_sum += d;
      const double off = std::abs(d) > reject_mm ? (reject_mm / std::abs(d)) * (reject_mm / std::abs(d)) : 1.0;
      a.r.points.push_back(make_point(tr->X - d * plane->n, off * ob.q * o1[cand[near].first].q * two_cam_weight(ob.fwhm, o1[cand[near].first].fwhm), 2, ob.px));
      ++a.r.stats.two_cam;
      a.gap_sum += tr->gap_mm;
      continue;
    }
    if (tr->gap_mm > cfg.max_gap_mm) { ++a.r.stats.rejected_plane; continue; }   // no plane to check against: the rays of a wrong pair do not meet
    add_two_cam(a, *tr, ob, o1[cand[near].first].fwhm, o1[cand[near].first].q, std::nullopt);
  }
  if (!plane) return;
  for (size_t k = 0; k < o1.size(); ++k) {   // cam 1 peaks nobody paired: one-camera points
    if (used[k]) continue;
    const Ray r1 = cam1_ray(m, o1[k].dir);
    const auto hit = intersect(r1, *plane);
    if (!hit) continue;
    a.r.points.push_back(make_point(*hit, o1[k].q * one_cam_weight(o1[k].fwhm, std::abs(plane->n.dot(r1.d))), 1, o1[k].px));
    ++a.r.stats.one_cam1;
  }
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
std::string hist_json(const std::array<std::array<int, ProfileStats::kDistBins>, ProfileStats::kAngleBins>& h) {
  std::string s = "[";
  for (size_t g = 0; g < h.size(); ++g) {
    s += std::string(g ? ", " : "") + "[";
    for (size_t k = 0; k < h[g].size(); ++k) s += std::string(k ? "," : "") + std::to_string(h[g][k]);
    s += "]";
  }
  return s + "]";
}
}  // namespace

ProfileResult build_profile(const StereoModel& m, const std::optional<Plane>& plane,
                            const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg) {
  Acc a;
  count_reasons(p0, a.r.stats.reasons_cam0);
  count_reasons(p1, a.r.stats.reasons_cam1);
  const auto o0 = ok_obs(m.cam0, p0, cfg.doubtful_weight, cfg.snr_ref);
  const auto o1 = ok_obs(m.cam1, p1, cfg.doubtful_weight, cfg.snr_ref);
  match_epipolar(a, m, plane, o0, o1, cfg);
  auto& s = a.r.stats;
  if (s.two_cam > 0) {
    s.gap_mean_mm = a.gap_sum / s.two_cam;
    s.plane_drift_mm = plane ? a.drift_sum / s.two_cam : 0.0;
  }
  return a.r;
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
  auto cam1 = [&](size_t i) { return line[i].source == 1; };   // its u, v are pixels of the other camera
  std::vector<size_t> order(line.size());
  std::iota(order.begin(), order.end(), size_t(0));
  std::sort(order.begin(), order.end(), [&](size_t a, size_t b) { return cam1(a) != cam1(b) ? cam1(b) : row(a) < row(b); });
  std::vector<char> keep(line.size(), 0);
  size_t first = 0;
  for (size_t k = 1; k <= order.size(); ++k) {
    if (k < order.size() && cam1(order[k]) == cam1(order[k - 1]) && row(order[k]) - row(order[k - 1]) <= kRowGap &&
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
  if (n > 0) {   // drift and gap are means over two-camera points: weight them by two_cam
    a.plane_drift_mm = (a.plane_drift_mm * a.two_cam + b.plane_drift_mm * b.two_cam) / n;
    a.gap_mean_mm = (a.gap_mean_mm * a.two_cam + b.gap_mean_mm * b.two_cam) / n;
  }
  for (size_t i = 0; i < a.reasons_cam0.size(); ++i) {
    a.reasons_cam0[i] += b.reasons_cam0[i];
    a.reasons_cam1[i] += b.reasons_cam1[i];
  }
  for (int g = 0; g < ProfileStats::kAngleBins; ++g)
    for (int k = 0; k < ProfileStats::kDistBins; ++k) {
      a.dist_cam0[size_t(g)][size_t(k)] += b.dist_cam0[size_t(g)][size_t(k)];
      a.dist_cam1[size_t(g)][size_t(k)] += b.dist_cam1[size_t(g)][size_t(k)];
    }
  a.two_cam = n;
  a.one_cam0 += b.one_cam0;
  a.one_cam1 += b.one_cam1;
  a.rejected_plane += b.rejected_plane;
  a.stray += b.stray;
  a.trimmed += b.trimmed;
  a.unmatched += b.unmatched;
  a.unmatched_none += b.unmatched_none;
  a.unmatched_multi += b.unmatched_multi;
}

void write_profile(const std::filesystem::path& dir, int step, const ProfileResult& r, double elapsed_ms) {
  std::filesystem::create_directories(dir);
  char stem[32];
  std::snprintf(stem, sizeof(stem), "step%03d", step);
  write_ply(dir / (std::string(stem) + ".ply"), r.points);
  char json_name[40];
  std::snprintf(json_name, sizeof(json_name), "%s.json", stem);
  write_profile_stats(dir / json_name, step, r.points.size(), r.stats, elapsed_ms);
}

void write_profile_stats(const std::filesystem::path& file, int step, size_t points, const ProfileStats& s, double elapsed_ms) {
  std::ofstream f(file, std::ios::trunc);
  if (!f) throw std::runtime_error("cannot write " + file.string());
  f << "{\n"
    << "  \"step\": " << step << ",\n"
    << "  \"points\": " << points << ",\n"
    << "  \"two_cam\": " << s.two_cam << ",\n"
    << "  \"one_cam0\": " << s.one_cam0 << ",\n"
    << "  \"one_cam1\": " << s.one_cam1 << ",\n"
    << "  \"rejected_plane\": " << s.rejected_plane << ",\n"
    << "  \"unmatched\": " << s.unmatched << ",\n"
    << "  \"stray\": " << s.stray << ",\n"
    << "  \"trimmed\": " << s.trimmed << ",\n"
    << "  \"unmatched_none\": " << s.unmatched_none << ",\n"
    << "  \"unmatched_multi\": " << s.unmatched_multi << ",\n"
    << "  \"plane_drift_mm\": " << num(s.plane_drift_mm) << ",\n"
    << "  \"gap_mean_mm\": " << num(s.gap_mean_mm) << ",\n"
    << "  \"plane_dist_hist\": {\"bin_mm\": 0.025, \"center_bin\": 20, \"angle_sin_edges\": [0.15, 0.25, 0.35], \"cam0\": " << hist_json(s.dist_cam0)
    << ", \"cam1\": " << hist_json(s.dist_cam1) << "},\n"
    << "  \"reasons_cam0\": " << reasons_json(s.reasons_cam0) << ",\n"
    << "  \"reasons_cam1\": " << reasons_json(s.reasons_cam1) << ",\n"
    << "  \"elapsed_ms\": " << num(elapsed_ms) << "\n"
    << "}\n";
  if (!f) throw std::runtime_error("write failed: " + file.string());
}
}  // namespace scanner
