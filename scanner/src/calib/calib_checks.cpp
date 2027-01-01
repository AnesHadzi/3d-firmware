#include "calib/calib_checks.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <map>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include "common/errors.hpp"
#include "common/util.hpp"
namespace scanner {
namespace {
namespace fs = std::filesystem;
fs::path board_file(const fs::path& dir) { return dir / "board_corners.json"; }
fs::path turntable_file(const fs::path& dir) { return dir / "turntable_check.json"; }
std::string table_date(const CalibFile& c) { return c.turntable ? c.turntable->date : ""; }

void store(const fs::path& f, const nlohmann::json& j) {
  try { write_file(f, j.dump() + "\n"); }
  catch (const std::exception& e) { std::fprintf(stderr, "warning: the result of the check is not stored: %s\n", e.what()); }
}
std::optional<nlohmann::json> stored(const fs::path& f, const char* key, const std::string& belongs_to) {
  std::ifstream in(f);
  if (!in) return std::nullopt;
  nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
  if (!j.is_object() || !j.contains(key) || j[key] != belongs_to) return std::nullopt;
  return j;
}

nlohmann::json corners_to(const Detection& d) {
  nlohmann::json xy = nlohmann::json::array();
  for (const cv::Point2f& p : d.corners) { xy.push_back(p.x); xy.push_back(p.y); }
  return {{"ids", d.ids}, {"xy", xy}};
}
Detection corners_from(const nlohmann::json& j) {
  Detection d;
  d.ids = j.at("ids").get<std::vector<int>>();
  const auto xy = j.at("xy").get<std::vector<float>>();
  if (xy.size() != 2 * d.ids.size()) throw CalibError("board corners: damaged");
  for (size_t i = 0; i < d.ids.size(); ++i) d.corners.emplace_back(xy[2 * i], xy[2 * i + 1]);
  return d;
}

// size (1 = right) and the squared distances from the epipolar lines (px) of one pair
struct Look { double size = 0, sum2 = 0; int n = 0; };
std::optional<Look> look(const StereoModel& m, const BoardConfig& board, const Detection& a, const Detection& b) {
  std::map<int, cv::Point2f> second;
  for (size_t i = 0; i < b.ids.size(); ++i) second[b.ids[i]] = b.corners[i];
  std::vector<int> ids;
  std::vector<cv::Point2d> px[2], n[2];
  for (size_t i = 0; i < a.ids.size(); ++i)
    if (const auto it = second.find(a.ids[i]); it != second.end()) { ids.push_back(a.ids[i]); px[0].push_back(a.corners[i]); px[1].push_back(it->second); }
  if (int(ids.size()) < kBoardCorners) return std::nullopt;
  cv::undistortPoints(px[0], n[0], m.cam0.K, m.cam0.dist);
  cv::undistortPoints(px[1], n[1], m.cam1.K, m.cam1.dist);
  const cv::Matx33d cross(0, -m.T[2], m.T[1], m.T[2], 0, -m.T[0], -m.T[1], m.T[0], 0), E = cross * m.R;
  const cv::Matx34d P0(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0);
  const cv::Matx34d P1(m.R(0, 0), m.R(0, 1), m.R(0, 2), m.T[0], m.R(1, 0), m.R(1, 1), m.R(1, 2), m.T[1], m.R(2, 0), m.R(2, 1), m.R(2, 2), m.T[2]);
  cv::Mat H;
  cv::triangulatePoints(P0, P1, n[0], n[1], H);
  H.convertTo(H, CV_64F);
  const std::vector<cv::Point3f> flat = object_points(board, ids);
  const int N = int(ids.size());
  Look out;
  out.n = N;
  std::vector<cv::Vec3d> X(ids.size()), Q(ids.size());
  cv::Vec3d mx(0, 0, 0), mq(0, 0, 0);
  for (int i = 0; i < N; ++i) {
    const size_t k = size_t(i);
    X[k] = cv::Vec3d(H.at<double>(0, i), H.at<double>(1, i), H.at<double>(2, i)) * (1 / H.at<double>(3, i));
    Q[k] = cv::Vec3d(flat[k].x, flat[k].y, flat[k].z);
    mx += X[k] * (1.0 / N); mq += Q[k] * (1.0 / N);
    const cv::Vec3d l = E * cv::Vec3d(n[0][k].x, n[0][k].y, 1);
    const double d = l.dot(cv::Vec3d(n[1][k].x, n[1][k].y, 1)) / std::hypot(l[0], l[1]) * m.cam1.K(0, 0);
    out.sum2 += d * d;
  }
  // The board as it is, turned onto the measured one (Kabsch): the scale between the two is the size.
  cv::Matx33d C = cv::Matx33d::zeros();
  double qq = 0, xq = 0;
  for (size_t k = 0; k < X.size(); ++k) { X[k] -= mx; Q[k] -= mq; C += X[k] * Q[k].t(); qq += Q[k].dot(Q[k]); }
  cv::Matx33d U, Vt;
  cv::Matx31d w;
  cv::SVD::compute(C, w, U, Vt);
  const cv::Matx33d R = U * cv::Matx33d::diag(cv::Vec3d(1, 1, cv::determinant(U * Vt) < 0 ? -1 : 1)) * Vt;
  for (size_t k = 0; k < X.size(); ++k) xq += X[k].dot(R * Q[k]);
  out.size = xq / qq;
  return out;
}
}  // namespace

BoardNumbers measure_board(const StereoModel& m, const BoardConfig& board, const std::vector<std::pair<Detection, Detection>>& pairs) {
  BoardNumbers c;
  double size = 0, sum2 = 0;
  int n = 0;
  for (const auto& [a, b] : pairs)
    if (const auto l = look(m, board, a, b)) { size += l->size; sum2 += l->sum2; c.corners += l->n; ++n; }
  if (!n) throw CalibError("no picture shows " + std::to_string(kBoardCorners) + " corners of the board to both cameras");
  c.size_pct = 100 * (size / n - 1);
  c.lines_px = std::sqrt(sum2 / c.corners);
  return c;
}

void save_board_numbers(const fs::path& dir, const CalibFile& calib, const std::vector<std::pair<Detection, Detection>>& pairs) {
  std::error_code ec;
  fs::remove(board_file(dir), ec);   // the last calibration's
  try {
    const BoardNumbers b = measure_board(calib.model, calib.board, pairs);
    nlohmann::json list = nlohmann::json::array();
    for (const auto& [x, y] : pairs) list.push_back({corners_to(x), corners_to(y)});
    store(board_file(dir), {{"calib_created", calib.created}, {"size_pct", b.size_pct}, {"lines_px", b.lines_px}, {"corners", b.corners}, {"pictures", list}});
  } catch (const CalibError& e) { std::fprintf(stderr, "warning: the calibration cannot be checked later: %s\n", e.what()); }
}

std::optional<CameraCheck> check_cameras(const fs::path& dir, const CalibFile& calib) {
  const auto j = stored(board_file(dir), "calib_created", calib.created);
  if (!j) return std::nullopt;
  try {
    std::vector<std::pair<Detection, Detection>> pairs;
    for (const auto& p : j->at("pictures")) pairs.emplace_back(corners_from(p.at(0)), corners_from(p.at(1)));
    CameraCheck c;
    c.then = {j->at("size_pct"), j->at("lines_px"), j->at("corners")};
    c.now = measure_board(calib.model, calib.board, pairs);
    c.pictures = int(pairs.size());
    c.ok = std::abs(c.now.size_pct - c.then.size_pct) <= kBoardSame && std::abs(c.now.lines_px - c.then.lines_px) <= kBoardSame && c.now.corners == c.then.corners;
    return c;
  } catch (const std::exception&) { return std::nullopt; }   // a damaged file
}

TurntableCheck check_turntable(const TurntableCalib& t, const AxisPose& level, double rms_px) {
  TurntableCheck c;
  c.lean_deg = level.tilt_deg;
  c.center_mm = std::hypot(level.shift_mm[0], level.shift_mm[1]) - cv::norm(t.center_offset_mm);
  c.height_mm = level.shift_mm[2] - (t.disc_on_axis ? t.disc_on_axis->t[2] : 0);
  c.rms_px = rms_px;
  c.ok = c.lean_deg <= kDiscLeanDeg && std::abs(c.center_mm) <= kDiscCenterMm && std::abs(c.height_mm) <= kDiscHeightMm && rms_px <= kDiscRmsPx;
  c.date = local_time("%Y-%m-%dT%H:%M:%S%z");
  return c;
}

std::string describe(const CameraCheck& c) {
  char b[240];
  std::snprintf(b, sizeof b, "%s: its own %d board pictures give sizes %+.3f %% and %.3f px between the cameras; at the calibration %+.3f %% and %.3f px",
                c.ok ? "unchanged" : "NOT CALIBRATED, calib.json has changed", c.pictures, c.now.size_pct, c.now.lines_px, c.then.size_pct, c.then.lines_px);
  return b;
}
std::string describe(const TurntableCheck& c) {
  char b[240];
  std::snprintf(b, sizeof b, "%s: the disc leans %.2f deg (limit %.1f), its center is %+.2f mm off (limit %.1f), its height %+.2f mm (limit %.1f), dots %.2f px (limit %.1f)",
                c.ok ? "calibrated" : "NOT CALIBRATED", c.lean_deg, kDiscLeanDeg, c.center_mm, kDiscCenterMm, c.height_mm, kDiscHeightMm, c.rms_px, kDiscRmsPx);
  return b;
}

void note_check(const fs::path& dir, const CalibFile& calib, const TurntableCheck& c) {
  store(turntable_file(dir), {{"turntable_date", table_date(calib)}, {"ok", c.ok}, {"lean_deg", c.lean_deg}, {"center_mm", c.center_mm}, {"height_mm", c.height_mm}, {"rms_px", c.rms_px}, {"cam_turn_deg", c.cam_turn_deg}, {"date", c.date}});
}
std::optional<TurntableCheck> last_turntable_check(const fs::path& dir, const CalibFile& calib) {
  const auto j = calib.turntable ? stored(turntable_file(dir), "turntable_date", table_date(calib)) : std::nullopt;
  if (!j) return std::nullopt;
  try { return TurntableCheck{j->at("ok"), j->at("lean_deg"), j->at("center_mm"), j->at("height_mm"), j->at("rms_px"), j->at("cam_turn_deg"), j->at("date")}; }
  catch (const nlohmann::json::exception&) { return std::nullopt; }
}
}  // namespace scanner
