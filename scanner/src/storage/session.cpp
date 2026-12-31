#include "storage/session.hpp"
#include <algorithm>
#include <cstdio>
#include <regex>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include "common/errors.hpp"
#include "common/util.hpp"
#include "storage/config_json.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
namespace scanner {
Session::Session(fs::path dir) : dir_(std::move(dir)) {
  if (dir_.filename().empty()) dir_ = dir_.parent_path();   // "dir/"
}

Session Session::create(const fs::path& dir, const Config& cfg, const std::string& software_version) {
  const Session s(dir);
  std::error_code ec;
  if (s.dir_.has_parent_path()) fs::create_directories(s.dir_.parent_path(), ec);
  if (!fs::create_directory(s.dir_, ec))
    throw CaptureError("cannot create " + s.dir_.string() + ": " + (ec ? ec.message() : "it exists already"));
  write_file(s.dir_ / "session.json", json{{"name", s.dir_.filename().string()}, {"created", local_time("%Y-%m-%dT%H:%M:%S%z")},
                                           {"software_version", software_version}, {"config", config_to_json(cfg)}}.dump(2) + "\n");
  return s;
}

Session Session::open(const fs::path& dir) {
  if (!fs::is_regular_file(dir / "session.json"))
    throw CaptureError("not a session (no session.json): " + dir.string());
  return Session(dir);
}

Session Session::open_or_create(const fs::path& dir, const Config& cfg, const std::string& software_version) {
  return fs::exists(dir) ? open(dir) : create(dir, cfg, software_version);
}

std::vector<fs::path> Session::pairs() const {
  static const std::regex re(R"(^\d{4}_calib_\d+$)");
  std::vector<fs::path> out;
  std::error_code ec;
  for (fs::directory_iterator it(dir_, ec), end; !ec && it != end; it.increment(ec))
    if (it->is_directory() && std::regex_match(it->path().filename().string(), re)) out.push_back(it->path());
  std::sort(out.begin(), out.end());
  return out;
}

fs::path Session::save_pair(const StereoPair& p, const PairMeta& m) {
  const std::vector<fs::path> before = pairs();
  char name[32];
  std::snprintf(name, sizeof name, "%04d_calib_0", before.empty() ? 1 : std::stoi(before.back().filename().string()) + 1);
  const fs::path folder = dir_ / name, tmp = dir_ / ("." + std::string(name) + ".tmp");
  std::error_code ec;
  fs::remove_all(tmp, ec);
  fs::create_directory(tmp, ec);
  if (ec) throw CaptureError("cannot create " + tmp.string() + ": " + ec.message());
  write_png16(tmp / "cam0.png", p.f0.img);
  write_png16(tmp / "cam1.png", p.f1.img);
  write_file(tmp / "pair.json", json{{"t_cam0_ns", p.f0.ts_ns}, {"t_cam1_ns", p.f1.ts_ns}, {"dt_us", double(p.dt_ns()) / 1000.0},
                                     {"seq_cam0", p.f0.sequence}, {"seq_cam1", p.f1.sequence},
                                     {"exposure_us", m.exposure_us}, {"gain", m.gain}, {"fps", m.fps}}.dump(2) + "\n");
  fs::rename(tmp, folder, ec);
  if (ec) throw CaptureError("cannot rename " + tmp.string() + " to " + folder.string() + ": " + ec.message());
  return folder;
}

void write_png16(const fs::path& file, const Image16& img) {
  if (img.empty() || img.data.size() != size_t(img.width) * size_t(img.height))
    throw CaptureError("cannot write empty or inconsistent image to " + file.string());
  cv::Mat m(img.height, img.width, CV_16UC1, const_cast<uint16_t*>(img.data.data()));
  bool ok = false;
  try { ok = cv::imwrite(file.string(), m, {cv::IMWRITE_PNG_COMPRESSION, 1}); }
  catch (const cv::Exception& e) { throw CaptureError("cannot write " + file.string() + ": " + e.what()); }
  if (!ok) throw CaptureError("cannot write " + file.string());
}

void write_stereo_png16(const fs::path& dir, const std::string& stem, const StereoPair& p, double keep_free_gb) {
  if (keep_free_gb > 0 && free_space_gb(dir) < keep_free_gb) throw CaptureError("too little space left in " + dir.string());
  fs::create_directories(dir);
  write_png16(dir / (stem + "_cam0.png"), p.f0.img);
  write_png16(dir / (stem + "_cam1.png"), p.f1.img);
}

Image16 read_png16(const fs::path& file) {
  cv::Mat m = cv::imread(file.string(), cv::IMREAD_UNCHANGED);
  if (m.empty()) throw CaptureError("cannot read image " + file.string());
  if (m.type() != CV_16UC1) throw CaptureError("not a 16-bit grayscale PNG: " + file.string());
  Image16 img(m.cols, m.rows);
  for (int y = 0; y < m.rows; ++y) {
    const uint16_t* row = m.ptr<uint16_t>(y);
    std::copy(row, row + m.cols, img.data.begin() + size_t(y) * m.cols);
  }
  return img;
}

double free_space_gb(const fs::path& p) {
  fs::path q = fs::absolute(p);
  while (!fs::exists(q) && q.has_parent_path() && q != q.parent_path()) q = q.parent_path();
  std::error_code ec;
  auto info = fs::space(q, ec);
  if (ec) throw CaptureError("cannot read free space of " + p.string() + ": " + ec.message());
  return double(info.available) / 1e9;
}
}  // namespace scanner
