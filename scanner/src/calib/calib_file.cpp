#include "calib/calib_file.hpp"
#include <chrono>
#include <ctime>
#include <fstream>
#include <nlohmann/json.hpp>
#include "common/errors.hpp"
namespace scanner {
namespace {
using nlohmann::json;
namespace fs = std::filesystem;

json mat_json(const cv::Matx33d& m) {   // row-major, 9 numbers
  json a = json::array();
  for (int i = 0; i < 9; ++i) a.push_back(m.val[i]);
  return a;
}
cv::Matx33d mat_from(const json& a) {
  if (!a.is_array() || a.size() != 9) throw std::runtime_error("expected 9 numbers");
  cv::Matx33d m;
  for (int i = 0; i < 9; ++i) m.val[i] = a.at(i).get<double>();
  return m;
}
json cam_json(const CameraModel& c, double rms) {
  return {{"K", mat_json(c.K)}, {"dist", c.dist}, {"size", {c.size.width, c.size.height}}, {"rms", rms}};
}
CameraModel cam_from(const json& j, double& rms) {
  CameraModel c;
  c.K = mat_from(j.at("K"));
  c.dist = j.at("dist").get<std::vector<double>>();
  const auto& s = j.at("size");
  c.size = cv::Size(s.at(0).get<int>(), s.at(1).get<int>());
  rms = j.at("rms").get<double>();
  return c;
}
std::string timestamp() {
  const std::time_t t = std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::tm tm{};
  localtime_r(&t, &tm);
  char b[32];
  std::strftime(b, sizeof b, "%Y-%m-%d_%H%M%S", &tm);
  return b;
}
}  // namespace

void save_calib(const fs::path& file, const CalibFile& c) {
  json j;
  j["version"] = c.version;
  j["created"] = c.created;
  j["software_version"] = c.software_version;
  j["board"] = {{"rows", c.board.rows},           {"cols", c.board.cols},
                {"square_x_mm", c.board.square_x_mm}, {"square_y_mm", c.board.square_y_mm},
                {"marker_ratio", c.board.marker_ratio}, {"dict", c.board.dictionary},
                {"legacy_pattern", c.board.legacy_pattern}};
  j["cam0"] = cam_json(c.model.cam0, c.rms0);
  j["cam1"] = cam_json(c.model.cam1, c.rms1);
  j["stereo"] = {{"R", mat_json(c.model.R)},
                 {"T", {c.model.T[0], c.model.T[1], c.model.T[2]}},
                 {"rms", c.rms_stereo},
                 {"baseline_mm", c.baseline_mm},
                 {"axis_angle_deg", c.axis_angle_deg}};
  if (c.laser_plane) {
    const Plane& p = *c.laser_plane;
    j["laser_plane"] = {{"n", {p.n[0], p.n[1], p.n[2]}}, {"d", p.d}, {"rms_mm", p.rms_mm},
                        {"n_points", p.n_points}, {"date", c.plane_date}};
  } else {
    j["laser_plane"] = nullptr;
  }
  std::error_code ec;
  if (file.has_parent_path()) fs::create_directories(file.parent_path(), ec);
  const fs::path tmp = file.string() + ".tmp";
  {
    std::ofstream o(tmp, std::ios::trunc);
    if (!o) throw CalibError("cannot write " + tmp.string());
    o << j.dump(2) << '\n';
    if (!o.flush()) throw CalibError("cannot write " + tmp.string());
  }
  if (fs::exists(file)) {   // keep the previous calibration
    const fs::path dir = file.parent_path();
    const std::string ts = timestamp();
    fs::path keep = dir / ("calib_" + ts + ".json");
    for (int k = 1; fs::exists(keep); ++k) keep = dir / ("calib_" + ts + "_" + std::to_string(k) + ".json");
    fs::rename(file, keep, ec);
    if (ec) throw CalibError("cannot keep previous " + file.string() + " as " + keep.string() + ": " + ec.message());
  }
  fs::rename(tmp, file, ec);
  if (ec) throw CalibError("cannot write " + file.string() + ": " + ec.message());
}

CalibFile load_calib(const fs::path& file) {
  std::ifstream in(file);
  if (!in) throw CalibError("calibration file not found: " + file.string());
  try {
    const json j = json::parse(in);
    CalibFile c;
    c.version = j.at("version").get<int>();
    c.created = j.value("created", "");
    c.software_version = j.value("software_version", "");
    const auto& b = j.at("board");
    c.board.rows = b.at("rows").get<int>();
    c.board.cols = b.at("cols").get<int>();
    c.board.square_x_mm = b.at("square_x_mm").get<double>();
    c.board.square_y_mm = b.at("square_y_mm").get<double>();
    c.board.dictionary = b.at("dict").get<std::string>();
    c.board.marker_ratio = b.value("marker_ratio", c.board.marker_ratio);
    c.board.legacy_pattern = b.value("legacy_pattern", c.board.legacy_pattern);
    c.model.cam0 = cam_from(j.at("cam0"), c.rms0);
    c.model.cam1 = cam_from(j.at("cam1"), c.rms1);
    const auto& s = j.at("stereo");
    c.model.R = mat_from(s.at("R"));
    const auto& T = s.at("T");
    c.model.T = cv::Vec3d(T.at(0).get<double>(), T.at(1).get<double>(), T.at(2).get<double>());
    c.rms_stereo = s.at("rms").get<double>();
    c.baseline_mm = s.at("baseline_mm").get<double>();
    c.axis_angle_deg = s.at("axis_angle_deg").get<double>();
    if (j.contains("laser_plane") && !j.at("laser_plane").is_null()) {
      const auto& lp = j.at("laser_plane");
      Plane p;
      const auto& n = lp.at("n");
      p.n = cv::Vec3d(n.at(0).get<double>(), n.at(1).get<double>(), n.at(2).get<double>());
      p.d = lp.at("d").get<double>();
      p.rms_mm = lp.at("rms_mm").get<double>();
      p.n_points = lp.at("n_points").get<int>();
      c.plane_date = lp.value("date", "");
      c.laser_plane = p;
    }
    return c;
  } catch (const CalibError&) {
    throw;
  } catch (const std::exception& e) {
    throw CalibError("invalid calibration file " + file.string() + ": " + e.what());
  }
}
void require_frame_size(const CalibFile& c, cv::Size cam0, cv::Size cam1) {
  const std::pair<const CameraModel*, cv::Size> cams[2] = {{&c.model.cam0, cam0}, {&c.model.cam1, cam1}};
  for (int i = 0; i < 2; ++i)
    if (cams[i].first->size != cams[i].second)
      throw CalibError("calibration is for cam" + std::to_string(i) + " frames of " + std::to_string(cams[i].first->size.width) + "x" +
                       std::to_string(cams[i].first->size.height) + ", the camera now delivers " + std::to_string(cams[i].second.width) + "x" +
                       std::to_string(cams[i].second.height) + " (rotate_deg changed?): run calibrate again");
}
}  // namespace scanner
