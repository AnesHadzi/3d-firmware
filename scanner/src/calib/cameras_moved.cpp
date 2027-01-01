#include "calib/cameras_moved.hpp"
#include <cstdio>
#include <fstream>
#include <nlohmann/json.hpp>
#include "common/util.hpp"
namespace scanner {
namespace {
std::filesystem::path note_file(const std::filesystem::path& dir) { return dir / "cameras_moved.json"; }
std::string table_date(const CalibFile& c) { return c.turntable ? c.turntable->date : ""; }
}  // namespace

void note_cameras(const std::filesystem::path& dir, const CalibFile& calib, std::optional<double> turn_deg) {
  std::error_code ec;
  if (turn_deg && *turn_deg <= kCamsMovedDeg) { std::filesystem::remove(note_file(dir), ec); return; }
  const nlohmann::json j{{"calib_created", calib.created}, {"turntable_date", table_date(calib)},
                         {"deg", turn_deg ? nlohmann::json(*turn_deg) : nlohmann::json(nullptr)}};
  try { write_file(note_file(dir), j.dump() + "\n"); }
  catch (const std::exception& e) { std::fprintf(stderr, "warning: cannot note that the cameras have moved: %s\n", e.what()); }
}

std::optional<CamerasMoved> cameras_moved(const std::filesystem::path& dir, const CalibFile& calib) {
  if (calib.turntable)
    if (const double deg = cv::norm(calib.turntable->cam1_turn) * 180 / CV_PI; deg > kCamsMovedDeg) return CamerasMoved{deg};
  std::ifstream in(note_file(dir));
  if (!in) return std::nullopt;
  const nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
  if (!j.is_object() || !j.contains("deg") || j.value("calib_created", "") != calib.created || j.value("turntable_date", "") != table_date(calib)) return std::nullopt;
  CamerasMoved m;
  if (j["deg"].is_number()) m.deg = j["deg"].get<double>();
  return m;
}
}  // namespace scanner
