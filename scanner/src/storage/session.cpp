#include "storage/session.hpp"
#include <algorithm>
#include <cctype>
#include <cstdio>
#include <ctime>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/imgcodecs.hpp>
#include "common/errors.hpp"
#include "storage/config_json.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
namespace scanner {
namespace {
std::string local_time(const char* fmt) {
  std::time_t t = std::time(nullptr);
  std::tm tm{};
  localtime_r(&t, &tm);
  char buf[64];
  std::strftime(buf, sizeof buf, fmt, &tm);
  return buf;
}
// Write to <file>.tmp, then rename: readers never see a half-written file.
void write_text_atomic(const fs::path& file, const std::string& text) {
  fs::path tmp = file; tmp += ".tmp";
  {
    std::ofstream out(tmp, std::ios::trunc);
    out << text;
    out.flush();
    if (!out) throw CaptureError("cannot write " + tmp.string());
  }
  std::error_code ec;
  fs::rename(tmp, file, ec);
  if (ec) throw CaptureError("cannot rename " + tmp.string() + " to " + file.string() + ": " + ec.message());
}
fs::path strip_trailing_slash(fs::path p) {
  p = p.lexically_normal();
  if (p.has_relative_path() && p.filename().empty()) p = p.parent_path();
  return p;
}
fs::path current_file(const fs::path& root) { return strip_trailing_slash(root).parent_path() / "current_session"; }

// Highest NNNN prefix of the session's pair folders (0 if none).
int last_pair_number(const fs::path& dir) {
  int best = 0;
  std::error_code ec;
  for (fs::directory_iterator it(dir, ec), end; !ec && it != end; it.increment(ec)) {
    const std::string n = it->path().filename().string();
    if (n.size() < 5 || n[4] != '_') continue;
    bool digits = true;
    for (int i = 0; i < 4; ++i) digits = digits && std::isdigit(static_cast<unsigned char>(n[i]));
    if (digits) best = std::max(best, std::stoi(n.substr(0, 4)));
  }
  return best;
}
}  // namespace

const char* to_string(FrameType t) {
  switch (t) {
    case FrameType::Calib: return "calib";
    case FrameType::LaserOn: return "laser_on";
    case FrameType::LaserOff: return "laser_off";
    case FrameType::Marker: return "marker";
    case FrameType::Snapshot: return "snapshot";
  }
  return "unknown";
}

Session::Session(fs::path dir) : dir_(std::move(dir)) {}

Session Session::create(const fs::path& root_in, const std::string& name, const Config& cfg, const std::string& software_version) {
  if (name.empty() || name == "." || name == ".." || name.find('/') != std::string::npos)
    throw CaptureError("invalid session name '" + name + "'");
  const fs::path root = strip_trailing_slash(root_in);
  std::error_code ec;
  fs::create_directories(root, ec);
  if (ec) throw CaptureError("cannot create sessions directory " + root.string() + ": " + ec.message());
  const std::string base = local_time("%Y-%m-%d_%H%M") + "_" + name;
  fs::path dir = root / base;
  for (int k = 2; fs::exists(dir); ++k) dir = root / (base + "_" + std::to_string(k));
  if (!fs::create_directory(dir, ec) || ec)
    throw CaptureError("cannot create session directory " + dir.string() + (ec ? ": " + ec.message() : ""));
  json j;
  j["name"] = name;
  j["created"] = local_time("%Y-%m-%dT%H:%M:%S%z");
  j["software_version"] = software_version;
  j["config"] = config_to_json(cfg);
  write_text_atomic(dir / "session.json", j.dump(2) + "\n");
  write_text_atomic(current_file(root), fs::absolute(dir).string() + "\n");
  return Session(fs::absolute(dir));
}

Session Session::open(const fs::path& dir) {
  if (!fs::is_regular_file(dir / "session.json"))
    throw CaptureError("not a session (no session.json): " + dir.string());
  return Session(strip_trailing_slash(dir));
}

void Session::select(const fs::path& root, const fs::path& dir) {
  const Session s = open(dir);
  write_text_atomic(current_file(root), fs::absolute(s.dir()).string() + "\n");
}

fs::path Session::current_file(const fs::path& root) { return scanner::current_file(root); }

Session Session::current(const fs::path& root) {
  const fs::path f = current_file(root);
  std::ifstream in(f);
  std::string line;
  if (!in || !std::getline(in, line)) throw CaptureError("no current session (" + f.string() + " missing): run 'scanner session new <name>'");
  while (!line.empty() && std::isspace(static_cast<unsigned char>(line.back()))) line.pop_back();
  if (line.empty()) throw CaptureError("no current session (" + f.string() + " empty): run 'scanner session new <name>'");
  return open(line);
}

fs::path Session::save_pair(const StereoPair& p, const PairMeta& m) {
  char num[16];
  std::snprintf(num, sizeof num, "%04d", last_pair_number(dir_) + 1);
  std::string name = std::string(num) + "_" + to_string(m.type);
  if (m.step >= 0) {
    char st[24];
    std::snprintf(st, sizeof st, "_step%03d", m.step);
    name += st;
  }
  name += "_" + std::to_string(m.index);
  const fs::path folder = dir_ / name;
  const fs::path tmp = dir_ / ("." + name + ".tmp");
  std::error_code ec;
  fs::remove_all(tmp, ec);
  fs::create_directory(tmp, ec);
  if (ec) throw CaptureError("cannot create " + tmp.string() + ": " + ec.message());
  write_png16(tmp / "cam0.png", p.f0.img);
  write_png16(tmp / "cam1.png", p.f1.img);
  json j;
  j["type"] = to_string(m.type);
  j["step"] = m.step;
  j["index"] = m.index;
  j["t_cam0_ns"] = p.f0.ts_ns;
  j["t_cam1_ns"] = p.f1.ts_ns;
  j["dt_us"] = double(p.dt_ns()) / 1000.0;
  j["seq_cam0"] = p.f0.sequence;
  j["seq_cam1"] = p.f1.sequence;
  j["exposure_us"] = m.exposure_us;
  j["gain"] = m.gain;
  j["fps"] = m.fps;
  write_text_atomic(tmp / "pair.json", j.dump(2) + "\n");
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

void write_stereo_png16(const fs::path& dir, const std::string& stem, const StereoPair& p) {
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
