#include "geometry/ply.hpp"
#include <bit>
#include <cstdio>
#include <cstring>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
namespace scanner {
static_assert(std::endian::native == std::endian::little, "PLY writer assumes a little-endian host");
namespace {
constexpr size_t kVertexBytes = kPlyVertexBytes;
constexpr int kCountDigits = 10;

std::string header_for(const std::string& count) {
  return std::string("ply\nformat binary_little_endian 1.0\n") + kSourceComment + "\nelement vertex " + count +
         "\nproperty float x\nproperty float y\nproperty float z\nproperty float weight\nproperty uchar source\n"
         "property uint frame\nproperty float u\nproperty float v\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n";
}

std::string body_of(const std::vector<ProfilePoint>& pts) {
  std::string buf(pts.size() * kVertexBytes, '\0');
  char* o = buf.data();
  for (const auto& p : pts) {
    const float v[4] = {p.X[0], p.X[1], p.X[2], p.weight};
    std::memcpy(o, v, sizeof v);
    o += sizeof v;
    *o++ = char(p.source);
    std::memcpy(o, &p.frame, sizeof p.frame);
    o += sizeof p.frame;
    const float uv[2] = {p.u, p.v};
    std::memcpy(o, uv, sizeof uv);
    o += sizeof uv;
    std::memcpy(o, p.color.data(), 3);
    o += 3;
  }
  return buf;
}
}  // namespace

std::string ply_bytes(const std::vector<ProfilePoint>& pts) { return header_for(std::to_string(pts.size())) + body_of(pts); }

void write_ply(const std::filesystem::path& file, const std::vector<ProfilePoint>& pts) {
  std::ofstream f(file, std::ios::binary | std::ios::trunc);
  if (!f) throw std::runtime_error("cannot write " + file.string());
  const std::string bytes = ply_bytes(pts);
  f.write(bytes.data(), std::streamsize(bytes.size()));
  if (!f) throw std::runtime_error("write failed: " + file.string());
}

std::vector<ProfilePoint> read_ply(const std::filesystem::path& file) {
  std::ifstream f(file, std::ios::binary);
  if (!f) throw std::runtime_error("cannot read " + file.string());
  std::string line;
  size_t n = 0;
  bool header_ok = false, magic = false;
  struct Prop { std::string name; size_t size; size_t offset; };
  std::vector<Prop> props;
  size_t stride = 0;
  while (std::getline(f, line)) {
    if (!magic) {
      if (line != "ply") throw std::runtime_error("not a PLY file: " + file.string());
      magic = true;
    } else if (line.rfind("element vertex ", 0) == 0) {
      n = std::stoul(line.substr(15));
    } else if (line.rfind("property ", 0) == 0) {
      std::istringstream s(line.substr(9));
      std::string type, name;
      s >> type >> name;
      const size_t sz = type == "float" || type == "uint" || type == "int" ? 4 : type == "uchar" ? 1 : 0;
      if (sz == 0) throw std::runtime_error("unsupported PLY property '" + line + "': " + file.string());
      props.push_back({name, sz, stride});
      stride += sz;
    } else if (line == "end_header") {
      header_ok = true;
      break;
    }
  }
  if (!header_ok) throw std::runtime_error("PLY header incomplete: " + file.string());
  std::string buf(n * stride, '\0');
  f.read(buf.data(), std::streamsize(buf.size()));
  if (size_t(f.gcount()) != buf.size()) throw std::runtime_error("PLY truncated: " + file.string());
  std::vector<ProfilePoint> out(n);
  for (size_t i = 0; i < n; ++i) {
    const char* in = buf.data() + i * stride;
    ProfilePoint& p = out[i];
    for (const Prop& pr : props) {
      float fv = 0;
      uint32_t uv = 0;
      if (pr.size == 4) { std::memcpy(&fv, in + pr.offset, 4); std::memcpy(&uv, in + pr.offset, 4); }
      if (pr.name == "x") p.X[0] = fv;
      else if (pr.name == "y") p.X[1] = fv;
      else if (pr.name == "z") p.X[2] = fv;
      else if (pr.name == "weight") p.weight = fv;
      else if (pr.name == "source") p.source = uint8_t(in[pr.offset]);
      else if (pr.name == "frame") p.frame = uv;
      else if (pr.name == "u") p.u = fv;
      else if (pr.name == "v") p.v = fv;
      else if (pr.name == "red") p.color[0] = uint8_t(in[pr.offset]);
      else if (pr.name == "green") p.color[1] = uint8_t(in[pr.offset]);
      else if (pr.name == "blue") p.color[2] = uint8_t(in[pr.offset]);
    }
  }
  return out;
}

PlyAppender::PlyAppender(const std::filesystem::path& file, bool append) : file_(file) {
  if (append && std::filesystem::is_regular_file(file)) {
    std::ifstream in(file, std::ios::binary);
    std::string head(512, '\0');
    in.read(head.data(), std::streamsize(head.size()));
    head.resize(size_t(in.gcount()));
    const size_t end = head.find("end_header\n"), at = head.find("element vertex ");
    if (end == std::string::npos || at == std::string::npos || at > end) throw std::runtime_error("not a scan file: " + file.string());
    count_pos_ = std::streamoff(at + 15);
    const size_t n = std::stoul(head.substr(at + 15, kCountDigits));
    const size_t body = end + 11;
    std::error_code ec;
    std::filesystem::resize_file(file, body + n * kPlyVertexBytes, ec);   // drop a half-written tail (a killed scan)
    n_ = n;
    f_.open(file, std::ios::binary | std::ios::in | std::ios::out);
    if (!f_) throw std::runtime_error("cannot open " + file.string());
    return;
  }
  {
    std::ofstream o(file, std::ios::binary | std::ios::trunc);
    if (!o) throw std::runtime_error("cannot write " + file.string());
    char zeros[kCountDigits + 1];
    std::snprintf(zeros, sizeof zeros, "%0*d", kCountDigits, 0);
    const std::string h = header_for(zeros);
    o.write(h.data(), std::streamsize(h.size()));
    count_pos_ = std::streamoff(h.find("element vertex ") + 15);
    if (!o) throw std::runtime_error("write failed: " + file.string());
  }
  f_.open(file, std::ios::binary | std::ios::in | std::ios::out);
  if (!f_) throw std::runtime_error("cannot open " + file.string());
}

void PlyAppender::append(const std::vector<ProfilePoint>& pts) {
  if (pts.empty()) return;
  const std::string body = body_of(pts);
  f_.seekp(0, std::ios::end);
  f_.write(body.data(), std::streamsize(body.size()));
  f_.flush();
  n_ += pts.size();
  char num[kCountDigits + 1];
  std::snprintf(num, sizeof num, "%0*zu", kCountDigits, n_);
  f_.seekp(count_pos_);
  f_.write(num, kCountDigits);
  f_.flush();
  if (!f_) throw std::runtime_error("write failed: " + file_.string());
}
}  // namespace scanner
