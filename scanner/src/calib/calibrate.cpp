#include "calib/calibrate.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <set>
#include <sstream>
#include <opencv2/calib3d.hpp>
#include "common/errors.hpp"
namespace scanner {
namespace {
std::string fmt(const char* f, double a) { char b[64]; std::snprintf(b, sizeof b, f, a); return b; }
std::string fmt2(const char* f, double a, double c) { char b[96]; std::snprintf(b, sizeof b, f, a, c); return b; }
void add_note(ViewReport& v, const std::string& s) { v.note += (v.note.empty() ? "" : "; ") + s; }

double median(std::vector<double> v) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  const size_t n = v.size();
  return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
}

// Outlier limit: factor x median, but never below an absolute floor (the RMS warning limit), so sharp data with a
// tiny median does not drop good views.
double outlier_limit(const std::vector<double>& errs, double factor, double floor) {
  return std::max(factor * median(errs), floor);
}
// Per-view outliers: indices (into errs) with err > outlier_limit.
std::vector<size_t> outliers(const std::vector<double>& errs, double factor, double floor) {
  const double lim = outlier_limit(errs, factor, floor);
  std::vector<size_t> out;
  for (size_t i = 0; i < errs.size(); ++i)
    if (errs[i] > lim) out.push_back(i);
  return out;
}

double coverage(const std::vector<std::vector<cv::Point2f>>& pts, cv::Size size) {
  if (size.width <= 0 || size.height <= 0) return 0;
  bool cell[4][4] = {};
  for (const auto& v : pts)
    for (const auto& p : v) {
      const int cx = std::clamp(int(p.x * 4 / size.width), 0, 3), cy = std::clamp(int(p.y * 4 / size.height), 0, 3);
      cell[cy][cx] = true;
    }
  int n = 0;
  for (auto& r : cell)
    for (bool c : r) n += c;
  return n / 16.0;
}

struct CamFit { CameraModel cam; double rms = 0; };

// Calibrate one camera on the views flagged usable; drops outliers and refits once. Updates used/err/note.
CamFit calibrate_one(int ci, const std::vector<Detection>& dets, const std::vector<cv::Size>& sizes,
                     std::vector<ViewReport>& views, const BoardConfig& board, const CalibLimits& lim) {
  auto used = [&](size_t i) -> bool& { return ci == 0 ? views[i].used0 : views[i].used1; };
  auto err = [&](size_t i) -> double& { return ci == 0 ? views[i].err0 : views[i].err1; };
  const std::string tag = "cam" + std::to_string(ci);
  cv::Size size;
  for (size_t i = 0; i < views.size(); ++i)
    if (used(i)) { size = sizes[i]; break; }
  CamFit fit;
  fit.cam.size = size;
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<size_t> idx;
    std::vector<std::vector<cv::Point3f>> obj;
    std::vector<std::vector<cv::Point2f>> img;
    for (size_t i = 0; i < views.size(); ++i)
      if (used(i)) { idx.push_back(i); obj.push_back(object_points(board, dets[i].ids)); img.push_back(dets[i].corners); }
    if (int(idx.size()) < lim.min_images_per_cam) return fit;   // caller reports
    cv::Mat K, D, per_view;
    std::vector<cv::Mat> rv, tv;
    cv::Mat sdi, sde;
    fit.rms = cv::calibrateCamera(obj, img, size, K, D, rv, tv, sdi, sde, per_view, 0,
                                  cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-12));
    K.convertTo(K, CV_64F);
    fit.cam.K = cv::Matx33d(K);
    D.convertTo(D, CV_64F);
    fit.cam.dist.assign(D.begin<double>(), D.end<double>());
    std::vector<double> errs(idx.size());
    for (size_t k = 0; k < idx.size(); ++k) errs[k] = err(idx[k]) = per_view.at<double>(int(k));
    if (pass == 1) break;
    const auto out = outliers(errs, lim.outlier_factor, lim.max_cam_rms_px);
    if (out.empty()) break;
    const double med = median(errs), limit = outlier_limit(errs, lim.outlier_factor, lim.max_cam_rms_px);
    for (size_t k : out) {
      used(idx[k]) = false;
      add_note(views[idx[k]], tag + " outlier (" + fmt2("err %.3f px > limit %.3f px", errs[k], limit) +
                                  fmt2(" = max(%.1f x median %.3f px,", lim.outlier_factor, med) +
                                  fmt(" floor %.2f px))", lim.max_cam_rms_px));
    }
  }
  return fit;
}

struct Pair { size_t view; std::vector<cv::Point3f> obj; std::vector<cv::Point2f> p0, p1; };

Pair common_points(size_t view, const Detection& a, const Detection& b, const BoardConfig& board) {
  Pair p{view, {}, {}, {}};
  std::vector<int> ids;
  for (size_t i = 0; i < a.ids.size(); ++i)
    for (size_t j = 0; j < b.ids.size(); ++j)
      if (a.ids[i] == b.ids[j]) { ids.push_back(a.ids[i]); p.p0.push_back(a.corners[i]); p.p1.push_back(b.corners[j]); }
  p.obj = object_points(board, ids);
  return p;
}
}  // namespace

CalibResult calibrate_stereo(const std::vector<CalibInput>& inputs, const BoardConfig& board, const CalibLimits& lim,
                             CalibResult* partial_on_error) {
  CalibResult r;
  auto fail = [&](const std::string& msg) {
    if (partial_on_error) *partial_on_error = r;
    throw CalibError(msg);
  };
  // 1. Detection.
  std::vector<Detection> d0(inputs.size()), d1(inputs.size());
  std::vector<cv::Size> s0(inputs.size()), s1(inputs.size());
  int legacy_like = 0;
  for (size_t i = 0; i < inputs.size(); ++i) {
    ViewReport v;
    v.name = inputs[i].name;
    for (int ci = 0; ci < 2; ++ci) {
      const cv::Mat& img = ci == 0 ? inputs[i].img0 : inputs[i].img1;
      Detection& d = ci == 0 ? d0[i] : d1[i];
      (ci == 0 ? s0[i] : s1[i]) = img.size();
      const std::string tag = "cam" + std::to_string(ci);
      if (img.empty()) { add_note(v, tag + ": no image"); continue; }
      d = detect_charuco(img, board);
      (ci == 0 ? v.markers0 : v.markers1) = d.markers;
      (ci == 0 ? v.corners0 : v.corners1) = int(d.corners.size());
      if (d.markers == 0) add_note(v, tag + ": no board");
      else if (d.corners.empty()) { add_note(v, tag + ": markers but 0 ChArUco corners (legacy_pattern?)"); ++legacy_like; }
      else if (int(d.corners.size()) < lim.min_corners)
        add_note(v, tag + ": " + std::to_string(d.corners.size()) + " corners < " + std::to_string(lim.min_corners));
      else (ci == 0 ? v.used0 : v.used1) = true;
    }
    r.views.push_back(v);
  }
  if (legacy_like > 0)
    r.warnings.push_back("markers found but no ChArUco corners in " + std::to_string(legacy_like) +
                         " images: check legacy_pattern");
  auto n_used = [&](int ci) {
    int n = 0;
    for (const auto& v : r.views) n += ci == 0 ? v.used0 : v.used1;
    return n;
  };
  auto too_few_cams = [&]() {
    const int n0 = n_used(0), n1 = n_used(1);
    if (n0 < lim.min_images_per_cam || n1 < lim.min_images_per_cam)
      fail("too few usable calibration images: cam0 " + std::to_string(n0) + ", cam1 " + std::to_string(n1) +
           " (need " + std::to_string(lim.min_images_per_cam) + " per camera, >= " + std::to_string(lim.min_corners) +
           " corners each)");
  };
  too_few_cams();

  // 2. Per-camera intrinsics.
  const CamFit f0 = calibrate_one(0, d0, s0, r.views, board, lim);
  const CamFit f1 = calibrate_one(1, d1, s1, r.views, board, lim);
  too_few_cams();
  r.model.cam0 = f0.cam; r.model.cam1 = f1.cam;
  r.rms0 = f0.rms; r.rms1 = f1.rms;
  {
    std::vector<std::vector<cv::Point2f>> c0, c1;
    for (size_t i = 0; i < r.views.size(); ++i) {
      if (r.views[i].used0) c0.push_back(d0[i].corners);
      if (r.views[i].used1) c1.push_back(d1[i].corners);
    }
    for (const auto& v : c0) r.pts0.insert(r.pts0.end(), v.begin(), v.end());
    for (const auto& v : c1) r.pts1.insert(r.pts1.end(), v.begin(), v.end());
    r.coverage0 = coverage(c0, f0.cam.size);
    r.coverage1 = coverage(c1, f1.cam.size);
  }

  // 3. Stereo extrinsics on pairs with enough common corners.
  std::vector<Pair> pairs;
  for (size_t i = 0; i < r.views.size(); ++i) {
    if (!r.views[i].used0 || !r.views[i].used1) continue;
    Pair p = common_points(i, d0[i], d1[i], board);
    if (int(p.obj.size()) < lim.min_corners) {
      add_note(r.views[i], "pair: " + std::to_string(p.obj.size()) + " common corners < " + std::to_string(lim.min_corners));
      continue;
    }
    r.views[i].used_pair = true;
    pairs.push_back(std::move(p));
  }
  auto too_few_pairs = [&]() {
    if (int(pairs.size()) < lim.min_pairs)
      fail("too few usable stereo pairs: " + std::to_string(pairs.size()) + " (need " + std::to_string(lim.min_pairs) +
           " with >= " + std::to_string(lim.min_corners) + " common corners)");
  };
  too_few_pairs();
  cv::Mat K0(f0.cam.K), D0(f0.cam.dist), K1(f1.cam.K), D1(f1.cam.dist);
  for (int pass = 0; pass < 2; ++pass) {
    std::vector<std::vector<cv::Point3f>> obj;
    std::vector<std::vector<cv::Point2f>> i0, i1;
    for (const auto& p : pairs) { obj.push_back(p.obj); i0.push_back(p.p0); i1.push_back(p.p1); }
    cv::Mat R, T, E, F, per_view;
    std::vector<cv::Mat> rv, tv;
    r.rms_stereo = cv::stereoCalibrate(obj, i0, i1, K0, D0, K1, D1, f0.cam.size, R, T, E, F, rv, tv, per_view,
                                       cv::CALIB_FIX_INTRINSIC,
                                       cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 100, 1e-12));
    R.convertTo(R, CV_64F); T.convertTo(T, CV_64F); per_view.convertTo(per_view, CV_64F);
    r.model.R = cv::Matx33d(R);
    r.model.T = cv::Vec3d(T.at<double>(0), T.at<double>(1), T.at<double>(2));
    std::vector<double> errs(pairs.size());
    for (size_t k = 0; k < pairs.size(); ++k) {
      const double e0 = per_view.at<double>(int(k), 0), e1 = per_view.at<double>(int(k), 1);
      errs[k] = r.views[pairs[k].view].err_stereo = std::sqrt(0.5 * (e0 * e0 + e1 * e1));
    }
    if (pass == 1) break;
    const auto out = outliers(errs, lim.outlier_factor, lim.max_stereo_rms_px);
    if (out.empty()) break;
    const double med = median(errs), limit = outlier_limit(errs, lim.outlier_factor, lim.max_stereo_rms_px);
    std::vector<Pair> keep;
    std::set<size_t> drop(out.begin(), out.end());
    for (size_t k = 0; k < pairs.size(); ++k) {
      if (!drop.count(k)) { keep.push_back(std::move(pairs[k])); continue; }
      ViewReport& v = r.views[pairs[k].view];
      v.used_pair = false;
      add_note(v, "pair outlier (" + fmt2("err %.3f px > limit %.3f px", errs[k], limit) +
                      fmt2(" = max(%.1f x median %.3f px,", lim.outlier_factor, med) +
                      fmt(" floor %.2f px))", lim.max_stereo_rms_px));
    }
    pairs = std::move(keep);
    too_few_pairs();
  }

  // 4. Derived numbers and warnings.
  r.baseline_mm = cv::norm(r.model.T);
  const cv::Vec3d z1 = r.model.R.t() * cv::Vec3d(0, 0, 1);
  r.axis_angle_deg = std::acos(std::clamp(z1[2] / cv::norm(z1), -1.0, 1.0)) * 180.0 / CV_PI;
  if (r.rms0 > lim.max_cam_rms_px) r.warnings.push_back(fmt2("cam0 RMS %.3f px > %.2f px", r.rms0, lim.max_cam_rms_px));
  if (r.rms1 > lim.max_cam_rms_px) r.warnings.push_back(fmt2("cam1 RMS %.3f px > %.2f px", r.rms1, lim.max_cam_rms_px));
  if (r.rms_stereo > lim.max_stereo_rms_px)
    r.warnings.push_back(fmt2("stereo RMS %.3f px > %.2f px", r.rms_stereo, lim.max_stereo_rms_px));
  if (std::abs(r.axis_angle_deg - lim.axis_angle_deg) > lim.axis_angle_tol_deg)
    r.warnings.push_back(fmt2("axis angle %.2f deg outside %.1f", r.axis_angle_deg, lim.axis_angle_deg) +
                         fmt(" +- %.1f deg", lim.axis_angle_tol_deg));
  if (r.coverage0 < lim.min_coverage) r.warnings.push_back(fmt2("cam0 coverage %.0f%% < %.0f%%", 100 * r.coverage0, 100 * lim.min_coverage));
  if (r.coverage1 < lim.min_coverage) r.warnings.push_back(fmt2("cam1 coverage %.0f%% < %.0f%%", 100 * r.coverage1, 100 * lim.min_coverage));
  return r;
}

std::string format_report(const CalibResult& r) {
  std::ostringstream o;
  char b[256];
  auto line = [&](const char* f, auto... a) { std::snprintf(b, sizeof b, f, a...); o << b << '\n'; };
  int u0 = 0, u1 = 0, up = 0;
  for (const auto& v : r.views) { u0 += v.used0; u1 += v.used1; up += v.used_pair; }
  o << "Stereo calibration report\n=========================\n";
  line("images: %zu, used cam0: %d, used cam1: %d, used pairs: %d", r.views.size(), u0, u1, up);
  line("RMS cam0: %.3f px, cam1: %.3f px, stereo: %.3f px", r.rms0, r.rms1, r.rms_stereo);
  line("baseline: %.2f mm, angle between optical axes: %.2f deg", r.baseline_mm, r.axis_angle_deg);
  line("coverage (4x4 grid): cam0 %.0f%%, cam1 %.0f%%", 100 * r.coverage0, 100 * r.coverage1);
  for (int ci = 0; ci < 2; ++ci) {
    const CameraModel& c = ci == 0 ? r.model.cam0 : r.model.cam1;
    line("cam%d: fx %.2f fy %.2f cx %.2f cy %.2f size %dx%d", ci, c.K(0, 0), c.K(1, 1), c.K(0, 2), c.K(1, 2),
         c.size.width, c.size.height);
    o << "  dist:";
    for (double d : c.dist) { std::snprintf(b, sizeof b, " %.5f", d); o << b; }
    o << '\n';
  }
  line("T: %.3f %.3f %.3f mm", r.model.T[0], r.model.T[1], r.model.T[2]);
  o << "\nwarnings:\n";
  if (r.warnings.empty()) o << "  none\n";
  for (const auto& w : r.warnings) o << "  WARNING: " << w << '\n';
  o << "\nper image (corners/markers, error px, used):\n";
  auto e = [](double v) { return v < 0 ? std::string("-") : fmt("%.3f", v); };
  for (const auto& v : r.views) {
    std::snprintf(b, sizeof b, "  %-24s cam0 %2d/%2d %6s %s  cam1 %2d/%2d %6s %s  pair %6s %s", v.name.c_str(),
                  v.corners0, v.markers0, e(v.err0).c_str(), v.used0 ? "used" : "----", v.corners1, v.markers1,
                  e(v.err1).c_str(), v.used1 ? "used" : "----", e(v.err_stereo).c_str(), v.used_pair ? "used" : "----");
    o << b;
    if (!v.note.empty()) o << "  (" << v.note << ")";
    o << '\n';
  }
  return o.str();
}
}  // namespace scanner
