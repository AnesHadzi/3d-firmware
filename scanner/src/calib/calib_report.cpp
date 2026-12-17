#include "calib/calib_report.hpp"
#include <algorithm>
namespace scanner {
std::vector<int> cell_counts(const std::vector<std::pair<double, double>>& pts, int w, int h) {
  std::vector<int> c(16, 0);
  if (w <= 0 || h <= 0) return c;
  for (const auto& p : pts) {
    const int cx = std::clamp(int(p.first * 4 / w), 0, 3), cy = std::clamp(int(p.second * 4 / h), 0, 3);
    ++c[size_t(cy * 4 + cx)];
  }
  return c;
}
namespace {
nlohmann::json points_json(const std::vector<cv::Point2f>& p) {
  nlohmann::json a = nlohmann::json::array();
  for (const auto& q : p) a.push_back({std::round(q.x * 10) / 10, std::round(q.y * 10) / 10});
  return a;
}
}  // namespace
nlohmann::json calib_report_json(const CalibResult& r, const std::string& error) {
  using nlohmann::json;
  json j;
  j["ok"] = error.empty();
  j["error"] = error;
  int u0 = 0, u1 = 0, up = 0;
  json views = json::array();
  for (const auto& v : r.views) {
    u0 += v.used0; u1 += v.used1; up += v.used_pair;
    views.push_back({{"name", v.name}, {"corners0", v.corners0}, {"corners1", v.corners1}, {"err0", v.err0}, {"err1", v.err1},
                     {"err_stereo", v.err_stereo}, {"used0", v.used0}, {"used1", v.used1}, {"used_pair", v.used_pair}, {"note", v.note}});
  }
  j["images"] = int(r.views.size()); j["used0"] = u0; j["used1"] = u1; j["used_pairs"] = up;
  j["rms0"] = r.rms0; j["rms1"] = r.rms1; j["rms_stereo"] = r.rms_stereo;
  j["baseline_mm"] = r.baseline_mm; j["axis_angle_deg"] = r.axis_angle_deg;
  j["coverage0"] = r.coverage0; j["coverage1"] = r.coverage1;
  j["warnings"] = r.warnings;
  j["views"] = views;
  json cams = json::array();
  for (int ci = 0; ci < 2; ++ci) {
    const CameraModel& c = ci == 0 ? r.model.cam0 : r.model.cam1;
    const std::vector<cv::Point2f>& pts = ci == 0 ? r.pts0 : r.pts1;
    std::vector<std::pair<double, double>> pp;
    for (const auto& q : pts) pp.emplace_back(q.x, q.y);
    cams.push_back({{"fx", c.K(0, 0)}, {"fy", c.K(1, 1)}, {"cx", c.K(0, 2)}, {"cy", c.K(1, 2)}, {"w", c.size.width}, {"h", c.size.height},
                    {"dist", c.dist}, {"cells", cell_counts(pp, c.size.width, c.size.height)}, {"pts", points_json(pts)}});
  }
  j["cams"] = cams;
  return j;
}
nlohmann::json corners_json(const cv::Mat& img0, const cv::Mat& img1, const BoardConfig& board) {
  nlohmann::json j;
  j["w"] = img0.cols; j["h"] = img0.rows;
  for (int ci = 0; ci < 2; ++ci) {
    const Detection d = detect_charuco(ci == 0 ? img0 : img1, board);
    j[ci == 0 ? "cam0" : "cam1"] = {{"n", int(d.corners.size())}, {"markers", d.markers}, {"pts", points_json(d.corners)}};
  }
  return j;
}
}  // namespace scanner
