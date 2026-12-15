#include "profile/profile.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <stdexcept>
namespace scanner {
namespace {
constexpr double kOneCamFactor = 1.96;   // 1.4^2: one-camera weight relative to a two-camera point

struct Obs { int line; cv::Point2d px; cv::Vec3d dir; double fwhm; };

// All Ok peaks of one camera with their unit directions in that camera's frame.
std::vector<Obs> ok_obs(const CameraModel& cam, const Peaks& pk) {
  std::vector<Obs> out;
  std::vector<cv::Point2d> px;
  for (size_t i = 0; i < pk.size(); ++i) {
    if (pk.reason[i] != Reason::Ok) continue;
    double x, y;
    peak_pixel(pk, i, x, y);
    if (!std::isfinite(x) || !std::isfinite(y)) continue;
    out.push_back({int(i), {x, y}, {}, pk.fwhm[i]});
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
double one_cam_weight(double f) { return 1.0 / (fw(f) * fw(f)) / kOneCamFactor; }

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

void add_two_cam(Acc& a, const Triangulated& tr, const Obs& o0, double f1, const std::optional<Plane>& plane) {
  a.r.points.push_back(make_point(tr.X, two_cam_weight(o0.fwhm, f1), 2, o0.px));
  ++a.r.stats.two_cam;
  a.gap_sum += tr.gap_mm;
  if (plane) a.drift_sum += signed_distance(*plane, tr.X);
}

void match_with_plane(Acc& a, const StereoModel& m, const Plane& plane, const Peaks& p1,
                      const std::vector<Obs>& o0, const std::vector<Obs>& o1, const ProfileConfig& cfg) {
  std::vector<int> obs_of_line(p1.size(), -1);
  for (size_t k = 0; k < o1.size(); ++k) obs_of_line[size_t(o1[k].line)] = int(k);
  std::vector<char> used(o1.size(), 0);
  const double reject_mm = cfg.plane_reject_sigma * std::max(plane.rms_mm, 0.01);
  for (const auto& ob : o0) {
    const Ray r0 = cam0_ray(ob.dir);
    const auto hit = intersect(r0, plane);
    if (!hit) { ++a.r.stats.unmatched; continue; }
    const cv::Point2d q = project_cam1(m, *hit);
    int best = -1;
    double best_d = cfg.match_radius_px;
    const double lc = line_coord(p1.axis, q);
    if (std::isfinite(lc)) {
      const long base = std::lround(lc);
      for (long L = base - 1; L <= base + 1; ++L) {
        if (L < 0 || L >= long(p1.size())) continue;
        const int k = obs_of_line[size_t(L)];
        if (k < 0) continue;
        const double d = cv::norm(o1[size_t(k)].px - q);
        if (d <= best_d) { best_d = d; best = k; }
      }
    }
    std::optional<Triangulated> tr;
    if (best >= 0) tr = triangulate_midpoint(r0, cam1_ray(m, o1[size_t(best)].dir));
    if (!tr) {   // no partner (or degenerate pair): one-camera point from the plane
      ++a.r.stats.unmatched;
      a.r.points.push_back(make_point(*hit, one_cam_weight(ob.fwhm), 0, ob.px));
      ++a.r.stats.one_cam0;
      continue;
    }
    used[size_t(best)] = 1;
    if (std::abs(signed_distance(plane, tr->X)) > reject_mm) { ++a.r.stats.rejected_plane; continue; }
    add_two_cam(a, *tr, ob, o1[size_t(best)].fwhm, plane);
  }
  for (size_t k = 0; k < o1.size(); ++k) {
    if (used[k]) continue;
    const auto hit = intersect(cam1_ray(m, o1[k].dir), plane);
    if (!hit) continue;
    a.r.points.push_back(make_point(*hit, one_cam_weight(o1[k].fwhm), 1, o1[k].px));
    ++a.r.stats.one_cam1;
  }
}

// Epipolar search. Candidates = cam1 peaks within match_radius_px of the epipolar line. Candidates on
// consecutive lines are one laser segment (a dense line always gives several close to the crossing);
// exactly one segment is required. Within it the crossing is interpolated between the two peaks that
// straddle the epipolar line, or the nearest peak is used if none straddle.
void match_epipolar(Acc& a, const StereoModel& m, const std::vector<Obs>& o0, const std::vector<Obs>& o1,
                    const ProfileConfig& cfg) {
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
      if (c == 0 || o1[cand[c].first].line != o1[cand[c - 1].first].line + 1) ++segments;
    if (segments != 1) {
      ++a.r.stats.unmatched;
      ++(segments == 0 ? a.r.stats.unmatched_none : a.r.stats.unmatched_multi);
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
    if (!tr) { ++a.r.stats.unmatched; continue; }
    add_two_cam(a, *tr, ob, o1[cand[near].first].fwhm, std::nullopt);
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
}  // namespace

ProfileResult build_profile(const StereoModel& m, const std::optional<Plane>& plane,
                            const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg) {
  Acc a;
  count_reasons(p0, a.r.stats.reasons_cam0);
  count_reasons(p1, a.r.stats.reasons_cam1);
  const auto o0 = ok_obs(m.cam0, p0);
  const auto o1 = ok_obs(m.cam1, p1);
  if (plane) match_with_plane(a, m, *plane, p1, o0, o1, cfg);
  else match_epipolar(a, m, o0, o1, cfg);
  auto& s = a.r.stats;
  if (s.two_cam > 0) {
    s.gap_mean_mm = a.gap_sum / s.two_cam;
    s.plane_drift_mm = plane ? a.drift_sum / s.two_cam : 0.0;
  }
  return a.r;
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
  a.two_cam = n;
  a.one_cam0 += b.one_cam0;
  a.one_cam1 += b.one_cam1;
  a.rejected_plane += b.rejected_plane;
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
    << "  \"unmatched_none\": " << s.unmatched_none << ",\n"
    << "  \"unmatched_multi\": " << s.unmatched_multi << ",\n"
    << "  \"plane_drift_mm\": " << num(s.plane_drift_mm) << ",\n"
    << "  \"gap_mean_mm\": " << num(s.gap_mean_mm) << ",\n"
    << "  \"reasons_cam0\": " << reasons_json(s.reasons_cam0) << ",\n"
    << "  \"reasons_cam1\": " << reasons_json(s.reasons_cam1) << ",\n"
    << "  \"elapsed_ms\": " << num(elapsed_ms) << "\n"
    << "}\n";
  if (!f) throw std::runtime_error("write failed: " + file.string());
}
}  // namespace scanner
