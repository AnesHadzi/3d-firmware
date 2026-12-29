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
  if (c.turntable) {
    const TurntableCalib& t = *c.turntable;
    json dots = json::array();
    for (const TableDot& d : t.table.dots)
      dots.push_back({d.X[0], d.X[1], d.X[2], d.n[0], d.n[1], d.n[2], d.radius, d.large ? 1 : 0});
    j["turntable"] = {{"dots", dots}, {"axis_R", mat_json(t.rig_from_axis.R)},
                      {"axis_t", {t.rig_from_axis.t[0], t.rig_from_axis.t[1], t.rig_from_axis.t[2]}},
                      {"ring_radius_mm", t.ring_radius_mm}, {"rms_px", t.rms_px}, {"frames", t.frames},
                      {"turn_deg", t.turn_deg}, {"tilt_std_deg", t.tilt_std_deg}, {"shift_std_mm", t.shift_std_mm},
                      {"center_offset_mm", {t.center_offset_mm[0], t.center_offset_mm[1]}},
                      {"dot_sights", t.dot_sights}, {"date", t.date}, {"cam1_fitted", t.cam1_fitted}};
    if (t.disc_on_axis)
      j["turntable"]["disc_on_axis"] = {{"R", mat_json(t.disc_on_axis->R)},
                                        {"t", {t.disc_on_axis->t[0], t.disc_on_axis->t[1], t.disc_on_axis->t[2]}}};
    if (t.tilt_axis) {
      const TiltAxis& a = *t.tilt_axis;
      j["turntable"]["tilt_axis"] = {{"p", {a.p[0], a.p[1], a.p[2]}}, {"u", {a.u[0], a.u[1], a.u[2]}},
                                     {"scale", a.scale}, {"residual_mm", a.residual_mm}};
    }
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
    if (j.contains("turntable") && !j.at("turntable").is_null()) {
      const auto& t = j.at("turntable");
      TurntableCalib tc;
      for (const auto& a : t.at("dots")) {
        if (!a.is_array() || a.size() != 8) throw std::runtime_error("turntable dot needs 8 numbers");
        TableDot d;
        d.X = cv::Vec3d(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>());
        d.n = cv::Vec3d(a.at(3).get<double>(), a.at(4).get<double>(), a.at(5).get<double>());
        d.radius = a.at(6).get<double>();
        d.large = a.at(7).get<int>() != 0;
        tc.table.dots.push_back(d);
      }
      tc.rig_from_axis.R = mat_from(t.at("axis_R"));
      const auto& at = t.at("axis_t");
      tc.rig_from_axis.t = cv::Vec3d(at.at(0).get<double>(), at.at(1).get<double>(), at.at(2).get<double>());
      tc.ring_radius_mm = t.value("ring_radius_mm", 0.0); tc.rms_px = t.value("rms_px", 0.0);
      tc.frames = t.value("frames", 0); tc.turn_deg = t.value("turn_deg", 0.0);
      tc.tilt_std_deg = t.value("tilt_std_deg", 0.0); tc.shift_std_mm = t.value("shift_std_mm", 0.0);
      tc.date = t.value("date", "");
      tc.cam1_fitted = t.value("cam1_fitted", false);
      if (t.contains("center_offset_mm")) {
        const auto& o = t.at("center_offset_mm");
        tc.center_offset_mm = cv::Vec2d(o.at(0).get<double>(), o.at(1).get<double>());
      }
      auto vec = [](const json& a) { return cv::Vec3d(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()); };
      if (t.contains("disc_on_axis")) {
        const auto& d = t.at("disc_on_axis");
        tc.disc_on_axis = Rigid{mat_from(d.at("R")), vec(d.at("t"))};
      }
      if (t.contains("tilt_axis")) {
        const auto& a = t.at("tilt_axis");
        tc.tilt_axis = TiltAxis{vec(a.at("p")), vec(a.at("u")), a.at("scale").get<double>(), a.at("residual_mm").get<double>()};
      }
      if (t.contains("dot_sights")) tc.dot_sights = t.at("dot_sights").get<std::vector<int>>();
      c.turntable = tc;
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
                       std::to_string(cams[i].second.height) + " : run calibrate again");
}
}  // namespace scanner
