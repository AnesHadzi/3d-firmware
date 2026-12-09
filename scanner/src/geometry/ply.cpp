#include "geometry/ply.hpp"
#include <bit>
#include <cstring>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
namespace scanner {
static_assert(std::endian::native == std::endian::little, "PLY writer assumes a little-endian host");
namespace {
constexpr size_t kVertexBytes = 4 * sizeof(float) + 1;
}

void write_ply(const std::filesystem::path& file, const std::vector<ProfilePoint>& pts) {
  std::ofstream f(file, std::ios::binary | std::ios::trunc);
  if (!f) throw std::runtime_error("cannot write " + file.string());
  f << "ply\nformat binary_little_endian 1.0\n" << kSourceComment << "\nelement vertex " << pts.size()
    << "\nproperty float x\nproperty float y\nproperty float z\nproperty float weight\nproperty uchar source\nend_header\n";
  std::string buf(pts.size() * kVertexBytes, '\0');
  char* o = buf.data();
  for (const auto& p : pts) {
    const float v[4] = {p.X[0], p.X[1], p.X[2], p.weight};
    std::memcpy(o, v, sizeof(v));
    o[sizeof(v)] = char(p.source);
    o += kVertexBytes;
  }
  f.write(buf.data(), std::streamsize(buf.size()));
  if (!f) throw std::runtime_error("write failed: " + file.string());
}

std::vector<ProfilePoint> read_ply(const std::filesystem::path& file) {
  std::ifstream f(file, std::ios::binary);
  if (!f) throw std::runtime_error("cannot read " + file.string());
  std::string line;
  size_t n = 0;
  bool header_ok = false, magic = false;
  while (std::getline(f, line)) {
    if (!magic) {
      if (line != "ply") throw std::runtime_error("not a PLY file: " + file.string());
      magic = true;
    } else if (line.rfind("element vertex ", 0) == 0) {
      n = std::stoul(line.substr(15));
    } else if (line == "end_header") {
      header_ok = true;
      break;
    }
  }
  if (!header_ok) throw std::runtime_error("PLY header incomplete: " + file.string());
  std::string buf(n * kVertexBytes, '\0');
  f.read(buf.data(), std::streamsize(buf.size()));
  if (size_t(f.gcount()) != buf.size()) throw std::runtime_error("PLY truncated: " + file.string());
  std::vector<ProfilePoint> out(n);
  const char* in = buf.data();
  for (auto& p : out) {
    float v[4];
    std::memcpy(v, in, sizeof(v));
    p.X = cv::Vec3f(v[0], v[1], v[2]);
    p.weight = v[3];
    p.source = uint8_t(in[sizeof(v)]);
    in += kVertexBytes;
  }
  return out;
}
}  // namespace scanner
