#include "storage/line_strips.hpp"
#include <algorithm>
#include <cstring>
#include <iterator>
#include "common/errors.hpp"
namespace scanner {
namespace {
constexpr char kMagic[] = "LSTRIP1\n";
constexpr size_t kMagicBytes = 8, kHeadBytes = kMagicBytes + 6, kBlockBytes = 8, kPieceBytes = 7;
constexpr int kNeighbors = 2, kSlant = 4;   // kSlant: pixels the laser may move from one line to the next
constexpr unsigned kEscape = 12, kEscapeBits = 11;
unsigned folded(int d) { return d >= 0 ? unsigned(2 * d) : unsigned(-2 * d - 1); }
unsigned code_bits(unsigned v, unsigned k) { return (v >> k) < kEscape ? (v >> k) + 1 + k : kEscape + kEscapeBits; }
// Appends the packed pixels to b and returns the k used, the one with the fewest bits.
uint8_t pack(const std::vector<unsigned>& v, std::vector<uint8_t>& b) {
  unsigned k = 0, best = ~0u;
  for (unsigned t = 0; t <= 9; ++t) {
    unsigned n = 0;
    for (unsigned x : v) n += code_bits(x, t);
    if (n < best) { best = n; k = t; }
  }
  uint64_t bits = 0; unsigned have = 0;
  for (unsigned x : v) {
    const unsigned q = x >> k;
    if (q < kEscape) { bits |= uint64_t((1u << q) - 1) << have; have += q + 1; bits |= uint64_t(x & ((1u << k) - 1)) << have; have += k; }
    else { bits |= uint64_t((1u << kEscape) - 1) << have; have += kEscape; bits |= uint64_t(x) << have; have += kEscapeBits; }
    for (; have >= 8; have -= 8, bits >>= 8) b.push_back(uint8_t(bits));
  }
  if (have) b.push_back(uint8_t(bits));
  return uint8_t(k);
}
// Reads n pixels from b at o and moves o behind them; false if the data ends before.
bool unpack(const std::vector<uint8_t>& b, size_t& o, unsigned k, size_t n, std::vector<uint16_t>& px) {
  size_t at = o * 8;
  const size_t end = b.size() * 8;
  bool ok = true;
  auto bit = [&]() -> unsigned { if (at >= end) { ok = false; return 0; } const unsigned r = b[at / 8] >> (at % 8) & 1; ++at; return r; };
  auto take = [&](unsigned c) { unsigned v = 0; for (unsigned i = 0; i < c; ++i) v |= bit() << i; return v; };
  for (int last = 0; px.size() < n && ok;) {
    unsigned q = 0;
    while (q < kEscape && bit()) ++q;
    const unsigned v = q < kEscape ? q << k | take(k) : take(kEscapeBits);
    last += v & 1 ? -int((v + 1) / 2) : int(v / 2);
    px.push_back(uint16_t(last & 1023));
  }
  o = (at + 7) / 8;
  return ok;
}
void put16(std::vector<uint8_t>& b, unsigned v) { b.push_back(uint8_t(v)); b.push_back(uint8_t(v >> 8)); }
unsigned get16(const uint8_t* p) { return p[0] | unsigned(p[1]) << 8; }
}  // namespace

LineStripWriter::LineStripWriter(const std::filesystem::path& file, int width, int height, LineAxis axis) : width_(width), height_(height) {
  if ((axis == LineAxis::Rows ? width : height) < kStripPixels) throw CaptureError("picture too small for laser lines");
  std::filesystem::create_directories(file.parent_path());
  f_.open(file, std::ios::binary | std::ios::trunc);
  buf_.assign(kMagic, kMagic + kMagicBytes);
  buf_.push_back(uint8_t(kStripHalf)); buf_.push_back(axis == LineAxis::Rows ? 0 : 1);
  put16(buf_, unsigned(width)); put16(buf_, unsigned(height));
  f_.write(reinterpret_cast<const char*>(buf_.data()), std::streamsize(buf_.size()));
  if (!f_) throw CaptureError("cannot write " + file.string());
  bytes_ = buf_.size();
}

void LineStripWriter::add(uint32_t frame, int cam, const Image16& img, const Image16* room, const Peaks& pk, const std::vector<uint8_t>& skip) {
  const bool rows = pk.axis == LineAxis::Rows;
  const int n = int(pk.size()), across = rows ? width_ : height_;
  if (img.width != width_ || img.height != height_ || n != (rows ? height_ : width_) || (room && (room->width != width_ || room->height != height_)))
    throw CaptureError("laser lines: the picture has another size");
  // A line with a laser: a bright spot that at least kNeighbors lines nearby have at about the same place. Noise has no such neighbors.
  std::vector<uint8_t> laser(size_t(n), 0);
  for (int i = 0; i < n; ++i) {
    if (pk.reason[size_t(i)] == Reason::NoLaser) continue;
    int near = 0;
    for (int j = std::max(0, i - kStripNear); j <= std::min(n - 1, i + kStripNear); ++j)
      near += j != i && pk.reason[size_t(j)] != Reason::NoLaser && std::abs(pk.col[size_t(j)] - pk.col[size_t(i)]) <= kSlant * std::abs(j - i) + 2;
    laser[size_t(i)] = near >= kNeighbors;
  }
  auto lit = [&](int i) { return laser[size_t(i)] != 0; };
  auto wanted = [&](int i) { return lit(i) && (skip.empty() || !skip[size_t(i)]); };
  auto pixel = [&](const Image16& m, int i, int k) { return int(rows ? m.at(k, i) : m.at(i, k)); };
  buf_.clear();
  put16(buf_, frame & 0xffff); put16(buf_, frame >> 16);
  buf_.push_back(uint8_t(cam)); buf_.push_back(0);
  put16(buf_, 0);   // the pieces, counted below
  unsigned pieces = 0;
  std::vector<unsigned> diffs;
  std::vector<int> at;   // the middles of the windows of a line
  for (int i = 0; i < n; ++i) {
    const int lo = std::max(0, i - kStripNear), hi = std::min(n - 1, i + kStripNear);
    bool keep = false;
    for (int j = lo; j <= hi && !keep; ++j) keep = wanted(j);
    if (!keep) continue;
    at.clear();
    for (int j = lo; j <= hi; ++j) if (lit(j)) at.push_back(pk.col[size_t(j)]);
    if (pk.reason[size_t(i)] == Reason::Split) {   // the brightest pixel away from the first spot
      int best = -1, top = 0;
      for (int k = 0; k < across; ++k)
        if (std::abs(k - pk.col[size_t(i)]) > kStripHalf)
          if (const int v = pixel(img, i, k) - (room ? pixel(*room, i, k) : 0); v > top) { top = v; best = k; }
      if (best >= 0) at.push_back(best);
    }
    std::sort(at.begin(), at.end());
    for (size_t a = 0; a < at.size();) {
      const int start = std::max(0, at[a] - kStripHalf);
      int end = std::min(across, at[a] + kStripHalf + 1);
      for (++a; a < at.size() && at[a] - kStripHalf <= end && at[a] + kStripHalf + 1 - start <= 255; ++a) end = std::max(end, std::min(across, at[a] + kStripHalf + 1));
      put16(buf_, unsigned(i)); put16(buf_, unsigned(start));
      buf_.push_back(uint8_t(pk.reason[size_t(i)])); buf_.push_back(uint8_t(end - start));
      const size_t k_at = buf_.size();
      buf_.push_back(0);
      diffs.clear();
      for (int k = start, last = 0; k < end; ++k) { const int v = std::min(pixel(img, i, k), 1023); diffs.push_back(folded(v - last)); last = v; }
      const uint8_t rice = pack(diffs, buf_);
      buf_[k_at] = rice;
      ++pieces;
    }
  }
  if (!pieces) return;
  if (pieces > 0xffff) throw CaptureError("too many laser lines in one picture");
  buf_[6] = uint8_t(pieces); buf_[7] = uint8_t(pieces >> 8);
  f_.write(reinterpret_cast<const char*>(buf_.data()), std::streamsize(buf_.size()));
  f_.flush();
  if (!f_) throw CaptureError("cannot write the laser lines");
  bytes_ += buf_.size();
}

void start_line_strips(const std::filesystem::path& scan_dir, const std::filesystem::path& lines_dir) {
  namespace fs = std::filesystem;
  const fs::path link = scan_dir / "laser_lines";
  std::error_code ec;
  if (fs::is_symlink(link)) fs::remove(link, ec);
  if (lines_dir.empty()) return;
  try {
    fs::create_directories(lines_dir);
    for (const auto& e : fs::directory_iterator(lines_dir)) {
      const std::string n = e.path().filename().string();
      if (e.is_regular_file() && n.starts_with("station_") && n.ends_with(".bin")) fs::remove(e.path());
    }
    fs::create_directory_symlink(fs::absolute(lines_dir), link);
  } catch (const fs::filesystem_error& e) { throw CaptureError(e.what()); }
}

StripFile read_line_strips(const std::filesystem::path& file) {
  std::ifstream in(file, std::ios::binary);
  const std::vector<uint8_t> b{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
  if (b.size() < kHeadBytes || std::memcmp(b.data(), kMagic, kMagicBytes) != 0 || b[kMagicBytes] != kStripHalf) throw CaptureError("not a laser line file: " + file.string());
  StripFile out;
  out.axis = b[kMagicBytes + 1] ? LineAxis::Cols : LineAxis::Rows;
  out.width = int(get16(&b[kMagicBytes + 2])); out.height = int(get16(&b[kMagicBytes + 4]));
  const unsigned lines = unsigned(out.axis == LineAxis::Rows ? out.height : out.width), across = unsigned(out.axis == LineAxis::Rows ? out.width : out.height);
  for (size_t o = kHeadBytes; o + kBlockBytes <= b.size();) {
    StripBlock k;
    k.frame = get16(&b[o]) | uint32_t(get16(&b[o + 2])) << 16; k.cam = b[o + 4];
    const size_t n = get16(&b[o + 6]);
    o += kBlockBytes;
    bool whole = true;
    for (size_t i = 0; i < n; ++i) {
      if (b.size() - o < kPieceBytes) { whole = false; break; }
      StripLine l;
      const unsigned pixels = b[o + 5], rice = b[o + 6];
      l.line = uint16_t(get16(&b[o])); l.start = uint16_t(get16(&b[o + 2])); l.reason = Reason(b[o + 4]);
      if (l.line >= lines || l.start + pixels > across || rice > 9) throw CaptureError("damaged laser line file: " + file.string());
      o += kPieceBytes;
      if (!unpack(b, o, rice, pixels, l.px)) { whole = false; break; }
      k.lines.push_back(std::move(l));
    }
    if (!whole) break;
    out.blocks.push_back(std::move(k));
  }
  return out;
}

Image16 strip_image(const StripFile& f, const StripBlock& b, const Image16* room) {
  if (room && (room->width != f.width || room->height != f.height)) throw CaptureError("laser lines: the picture without the laser has another size");
  Image16 img = room ? *room : Image16(f.width, f.height);
  for (const StripLine& l : b.lines)
    for (size_t k = 0; k < l.px.size(); ++k) (f.axis == LineAxis::Rows ? img.at(int(l.start + k), l.line) : img.at(l.line, int(l.start + k))) = l.px[k];
  return img;
}
}  // namespace scanner
